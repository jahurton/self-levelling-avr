import csv
import math
import queue
import struct
import threading
import time
from collections import deque
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import serial
import serial.tools.list_ports
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

# --- Protocol Constants (Matches UART.c) ---
TELEM_SOF = 0x03
TELEM_EOF = 0xFC
TELEM_LEN = 15  # 1 SOF + 13 payload bytes + 1 EOF

CTRL_SOF = 0x05
CTRL_EOF = 0xFA

STATE_NAMES = {
    0: "0: IDLE",
    1: "1: ACTIVE (Self-Levelling)",
    2: "2: MANUAL",
    3: "3: STOPPED (User SW0)",
    4: "4: STOPPED (Stall Fault)",
    5: "5: SLEEP",
    255: "255: I2C Error",
}

# Servo safe limits
SERVO_A_MIN, SERVO_A_MID, SERVO_A_MAX = 700, 1500, 2200
SERVO_B_MIN, SERVO_B_MID, SERVO_B_MAX = 700, 1500, 2200

HISTORY_LEN = 6000  # Up to ~60 s of history at 100 Hz for timescale changes


class TiltMeasurement:
    """Running statistics for X and Y tilt (plus RMS of consecutive differences)."""

    def __init__(self):
        self.count = 0
        self.mean = 0.0
        self.m2 = 0.0
        self.min_val = math.inf
        self.max_val = -math.inf
        self.prev_val = None
        self.diff_sq_sum = 0.0
        self.diff_count = 0

    def add(self, val: float):
        self.count += 1
        delta = val - self.mean
        self.mean += delta / self.count
        delta2 = val - self.mean
        self.m2 += delta * delta2

        if val < self.min_val:
            self.min_val = val
        if val > self.max_val:
            self.max_val = val

        if self.prev_val is not None:
            diff = val - self.prev_val
            self.diff_sq_sum += diff * diff
            self.diff_count += 1
        self.prev_val = val

    @property
    def std(self) -> float:
        if self.count < 2:
            return 0.0
        return math.sqrt(self.m2 / (self.count - 1))

    @property
    def rms_diff(self) -> float:
        if self.diff_count == 0:
            return 0.0
        return math.sqrt(self.diff_sq_sum / self.diff_count)


class PlatformControlGUI:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("ATmega328PB Self-Levelling Platform Control Panel")
        self.root.geometry("1360x780")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        # Serial & threading state
        self.ser = None
        self.rx_thread = None
        self.running = False
        self.data_lock = threading.Lock()

        # Telemetry buffers
        self.telem_queue = queue.Queue(maxsize=2000)
        self._last_draw_time = 0.0
        self._last_plot_data = None

        self.timescale_s = 6.0
        self._ylim_min = -25.0
        self._ylim_max = 25.0
        self.manual_ylim = False

        self.t0 = time.monotonic()
        self.time_buf = deque(maxlen=HISTORY_LEN)
        self.xtilt_buf = deque(maxlen=HISTORY_LEN)
        self.ytilt_buf = deque(maxlen=HISTORY_LEN)
        self.ztilt_buf = deque(maxlen=HISTORY_LEN)
        self.servoa_buf = deque(maxlen=HISTORY_LEN)
        self.servob_buf = deque(maxlen=HISTORY_LEN)
        self.log_rows = []

        self.latest_state = 0
        self.latest_opmode = 0
        self.pkt_count = 0
        self.last_rate_time = time.monotonic()
        self.last_rate_pkts = 0
        self.paused = False

        # Sensor measurement state
        self.measuring = False
        self.timed_measurement = False
        self.meas_end_mono = None
        self.meas_x = TiltMeasurement()
        self.meas_y = TiltMeasurement()

        # Control variables (uint16 values sent over UART)
        self.port_var = tk.StringVar(value="COM3")
        self.baud_var = tk.IntVar(value=57600)

        self.kp_x10_var = tk.IntVar(value=240)
        self.ki_x10_var = tk.IntVar(value=1700)
        self.kd_x10_var = tk.IntVar(value=7)
        self.intlim_x10_var = tk.IntVar(value=7000)
        self.opmode_var = tk.IntVar(value=0)

        self.servoa_var = tk.IntVar(value=SERVO_A_MID)
        self.servob_var = tk.IntVar(value=SERVO_B_MID)
        self.manual_en_var = tk.BooleanVar(value=False)
        self.manual_widgets = []

        # Plot view controls
        self.timescale_var = tk.StringVar(value="6.0")
        self.ylim_min_var = tk.StringVar(value="-25.0")
        self.ylim_max_var = tk.StringVar(value="25.0")

        # Status & measurement labels
        self.conn_status_var = tk.StringVar(value="Disconnected")
        self.board_state_var = tk.StringVar(value="State: --")
        self.board_opmode_var = tk.StringVar(value="Echoed OpMode: --")
        self.rate_var = tk.StringVar(value="Rate: 0 Hz")
        self.readout_var = tk.StringVar(value="X: -- °   Y: -- °   A: -- µs   B: -- µs")
        self.meas_status_var = tk.StringVar(value="Meas: Idle (n=0)")
        self.meas_x_var = tk.StringVar(value="X  avg:--  min:--  max:--  sd:--      rmsΔ:--")
        self.meas_y_var = tk.StringVar(value="Y  avg:--  min:--  max:--  sd:--      rmsΔ:--")

        self._build_ui()
        self.refresh_ports()
        self.root.after(50, self._update_plots)

    def _build_ui(self):
        # Top Connection Bar
        top_bar = ttk.Frame(self.root, padding=(10, 8))
        top_bar.pack(side=tk.TOP, fill=tk.X)

        ttk.Label(top_bar, text="Serial Port:").pack(side=tk.LEFT)
        self.port_combo = ttk.Combobox(top_bar, textvariable=self.port_var, width=12, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=(4, 4))

        ttk.Button(top_bar, text="Refresh", width=8, command=self.refresh_ports).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Label(top_bar, text="Baud:").pack(side=tk.LEFT)
        ttk.Entry(top_bar, textvariable=self.baud_var, width=8).pack(side=tk.LEFT, padx=(4, 10))

        self.connect_btn = ttk.Button(top_bar, text="Connect", width=12, command=self.toggle_connection)
        self.connect_btn.pack(side=tk.LEFT, padx=(0, 12))

        ttk.Label(top_bar, textvariable=self.conn_status_var, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 18))
        ttk.Label(top_bar, textvariable=self.board_state_var, font=("Segoe UI", 9, "bold")).pack(side=tk.LEFT, padx=(0, 18))
        ttk.Label(top_bar, textvariable=self.board_opmode_var).pack(side=tk.LEFT, padx=(0, 18))
        ttk.Label(top_bar, textvariable=self.rate_var).pack(side=tk.RIGHT)

        ttk.Separator(self.root, orient=tk.HORIZONTAL).pack(fill=tk.X)

        # Main Split Area
        main_pane = ttk.Frame(self.root, padding=8)
        main_pane.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Left Control Sidebar
        sidebar = ttk.Frame(main_pane, width=345)
        sidebar.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        sidebar.pack_propagate(False)

        # --- PID Gains Group ---
        pid_box = ttk.LabelFrame(sidebar, text="PID & Integrator Tuning (uint16 -> ÷10 float)", padding=10)
        pid_box.pack(fill=tk.X, pady=(0, 10))

        self._add_scaled_param_row(pid_box, 0, "Kp (×10):", self.kp_x10_var, 0, 1000, 5, "µs/deg")
        self._add_scaled_param_row(pid_box, 1, "Ki (×10):", self.ki_x10_var, 0, 2000, 10, "µs/deg·s")
        self._add_scaled_param_row(pid_box, 2, "Kd (×10):", self.kd_x10_var, 0, 500, 1, "µs/dps")
        self._add_scaled_param_row(pid_box, 3, "Int Limit (×10):", self.intlim_x10_var, 0, 6000, 50, "µs")

        ttk.Label(pid_box, text="Op Mode (int):").grid(row=4, column=0, sticky=tk.W, pady=(8, 2))
        op_spin = ttk.Spinbox(
            pid_box, from_=0, to=255, textvariable=self.opmode_var, width=8, command=self.send_ctrl_packet
        )
        op_spin.grid(row=4, column=1, sticky=tk.W, padx=4, pady=(8, 2))
        op_spin.bind("<Return>", lambda _e: self.send_ctrl_packet())

        btn_row = ttk.Frame(pid_box)
        btn_row.grid(row=5, column=0, columnspan=3, sticky=tk.EW, pady=(10, 0))
        ttk.Button(btn_row, text="Send Parameters", command=self.send_ctrl_packet).pack(
            side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4)
        )
        ttk.Button(btn_row, text="Reset Defaults", command=self.reset_defaults).pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )

        # --- Manual Servo Control Group ---
        servo_box = ttk.LabelFrame(sidebar, text="Manual Servo Positioning", padding=10)
        servo_box.pack(fill=tk.X, pady=(0, 10))

        chk = ttk.Checkbutton(
            servo_box,
            text="Enable Manual Servo Mode (CTRL_MANUAL)",
            variable=self.manual_en_var,
            command=self._on_manual_toggle,
        )
        chk.pack(anchor=tk.W, pady=(0, 6))

        self._add_servo_control(servo_box, "Servo A (µs):", self.servoa_var, SERVO_A_MIN, SERVO_A_MAX)
        self._add_servo_control(servo_box, "Servo B (µs):", self.servob_var, SERVO_B_MIN, SERVO_B_MAX)

        center_btn = ttk.Button(
            servo_box,
            text=f"Center Midpoints ({SERVO_A_MID} / {SERVO_B_MID} µs)",
            command=self.center_servos,
        )
        center_btn.pack(fill=tk.X, pady=(6, 2))
        self.manual_widgets.append(center_btn)

        ttk.Label(
            servo_box,
            text="Uncheck (or press SW0) to resume self-levelling.",
            foreground="#555555",
            font=("Segoe UI", 8),
        ).pack(anchor=tk.W, pady=(2, 0))

        self._set_manual_controls_state(False)

        # --- Plot & Axis Controls ---
        axis_box = ttk.LabelFrame(sidebar, text="Graph Axis Settings", padding=10)
        axis_box.pack(fill=tk.X, pady=(0, 10))

        ts_row = ttk.Frame(axis_box)
        ts_row.pack(fill=tk.X, pady=(0, 6))
        ttk.Label(ts_row, text="Timescale (s):").pack(side=tk.LEFT)
        ts_entry = ttk.Entry(ts_row, textvariable=self.timescale_var, width=8)
        ts_entry.pack(side=tk.LEFT, padx=(6, 6))
        ts_entry.bind("<Return>", lambda _e: self.apply_axis_settings())
        ttk.Button(ts_row, text="Apply", width=7, command=self.apply_axis_settings).pack(side=tk.RIGHT)

        ylim_row = ttk.Frame(axis_box)
        ylim_row.pack(fill=tk.X)
        ttk.Label(ylim_row, text="Tilt Y (deg):").pack(side=tk.LEFT)
        ymin_entry = ttk.Entry(ylim_row, textvariable=self.ylim_min_var, width=7)
        ymin_entry.pack(side=tk.LEFT, padx=(6, 4))
        ymin_entry.bind("<Return>", lambda _e: self.apply_axis_settings())
        ttk.Label(ylim_row, text="to").pack(side=tk.LEFT)
        ymax_entry = ttk.Entry(ylim_row, textvariable=self.ylim_max_var, width=7)
        ymax_entry.pack(side=tk.LEFT, padx=(4, 4))
        ymax_entry.bind("<Return>", lambda _e: self.apply_axis_settings())
        ttk.Button(ylim_row, text="Auto", width=6, command=self.enable_auto_ylim).pack(side=tk.RIGHT)

        # --- Plot & Logging Tools ---
        plot_box = ttk.LabelFrame(sidebar, text="Plot & Data Capture", padding=10)
        plot_box.pack(fill=tk.X)

        p_btns = ttk.Frame(plot_box)
        p_btns.pack(fill=tk.X)
        self.pause_btn = ttk.Button(p_btns, text="Pause Plot", command=self.toggle_pause)
        self.pause_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        ttk.Button(p_btns, text="Clear Plot", command=self.clear_plot).pack(side=tk.LEFT, fill=tk.X, expand=True)

        ttk.Button(plot_box, text="Export Session to CSV...", command=self.export_csv).pack(fill=tk.X, pady=(8, 0))

        # Right Live Plots + Readout/Measurement Bar
        plot_frame = ttk.Frame(main_pane)
        plot_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        header_bar = ttk.Frame(plot_frame)
        header_bar.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(header_bar, textvariable=self.readout_var, font=("Consolas", 10, "bold")).pack(side=tk.LEFT)

        meas_panel = ttk.Frame(header_bar)
        meas_panel.pack(side=tk.RIGHT)

        meas_btns = ttk.Frame(meas_panel)
        meas_btns.pack(side=tk.LEFT, padx=(0, 8))

        self.meas_btn = ttk.Button(meas_btns, text="Start Measurement", command=self.toggle_measurement)
        self.meas_btn.pack(fill=tk.X, pady=(0, 2))

        meas_sub_btns = ttk.Frame(meas_btns)
        meas_sub_btns.pack(fill=tk.X)
        self.timed_meas_btn = ttk.Button(meas_sub_btns, text="Timed", width=8, command=self.start_timed_measurement)
        self.timed_meas_btn.pack(side=tk.LEFT, padx=(0, 2))
        ttk.Button(meas_sub_btns, text="Reset", width=8, command=self.reset_measurement).pack(side=tk.LEFT)

        stats_col = ttk.Frame(meas_panel)
        stats_col.pack(side=tk.LEFT)
        ttk.Label(stats_col, textvariable=self.meas_status_var, font=("Consolas", 8, "bold")).pack(anchor=tk.W)
        ttk.Label(stats_col, textvariable=self.meas_x_var, font=("Consolas", 8)).pack(anchor=tk.W)
        ttk.Label(stats_col, textvariable=self.meas_y_var, font=("Consolas", 8)).pack(anchor=tk.W)

        self.fig = Figure(figsize=(8.6, 6.4), dpi=100)
        self.fig.subplots_adjust(left=0.09, right=0.97, top=0.94, bottom=0.08, hspace=0.28)

        self.ax_tilt = self.fig.add_subplot(2, 1, 1)
        self.ax_tilt.set_title("Platform Orientation (MPU-6050 Complementary Filter)")
        self.ax_tilt.set_ylabel("Tilt (deg)")
        self.ax_tilt.grid(True, linestyle="--", alpha=0.45)
        self.ax_tilt.axhline(0.0, color="#666666", linewidth=0.9, linestyle=":")
        (self.line_x,) = self.ax_tilt.plot([], [], label="X Tilt (deg)", color="#1f77b4", linewidth=1.6)
        (self.line_y,) = self.ax_tilt.plot([], [], label="Y Tilt (deg)", color="#e3346f", linewidth=1.6)
        self.ax_tilt.legend(loc="upper right")

        self.ax_servo = self.fig.add_subplot(2, 1, 2, sharex=self.ax_tilt)
        self.ax_servo.set_title("Servo PWM Pulse Widths")
        self.ax_servo.set_xlabel("Time (s)")
        self.ax_servo.set_ylabel("Pulse (µs)")
        self.ax_servo.set_ylim(650, 2250)
        self.ax_servo.grid(True, linestyle="--", alpha=0.45)
        (self.line_sa,) = self.ax_servo.plot([], [], label="Servo A (µs)", color="#d98200", linewidth=1.6)
        (self.line_sb,) = self.ax_servo.plot([], [], label="Servo B (µs)", color="#2ca02c", linewidth=1.6)
        self.ax_servo.legend(loc="upper right")

        self.canvas = FigureCanvasTkAgg(self.fig, master=plot_frame)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

    def _add_scaled_param_row(self, parent, row, label, var, min_v, max_v, step, unit):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky=tk.W, pady=3)
        spin = ttk.Spinbox(
            parent, from_=min_v, to=max_v, increment=step, textvariable=var, width=8, command=self.send_ctrl_packet
        )
        spin.grid(row=row, column=1, sticky=tk.W, padx=4, pady=3)
        spin.bind("<Return>", lambda _e: self.send_ctrl_packet())

        eff_lbl = ttk.Label(parent, text=f"= {var.get() / 10.0:.1f} {unit}", width=15)
        eff_lbl.grid(row=row, column=2, sticky=tk.W)

        def update_lbl(*_args):
            try:
                eff_lbl.config(text=f"= {var.get() / 10.0:.1f} {unit}")
            except tk.TclError:
                pass

        var.trace_add("write", update_lbl)

    def _add_servo_control(self, parent, label, var, min_us, max_us):
        row_frame = ttk.Frame(parent)
        row_frame.pack(fill=tk.X, pady=(4, 0))
        ttk.Label(row_frame, text=label).pack(side=tk.LEFT)

        spin = ttk.Spinbox(
            row_frame, from_=min_us, to=max_us, increment=5, textvariable=var, width=7, command=self.send_ctrl_packet
        )
        spin.pack(side=tk.RIGHT)
        spin.bind("<Return>", lambda _e: self.send_ctrl_packet())

        scale = tk.Scale(
            parent, from_=min_us, to=max_us, orient=tk.HORIZONTAL, showvalue=False, variable=var, resolution=5
        )
        scale.pack(fill=tk.X, pady=(0, 4))
        scale.bind("<ButtonRelease-1>", lambda _e: self.send_ctrl_packet())

        self.manual_widgets.extend([spin, scale])

    def _set_manual_controls_state(self, enabled: bool):
        state_str = "normal" if enabled else "disabled"
        for w in self.manual_widgets:
            w.config(state=state_str)

    def _on_manual_toggle(self):
        enabled = self.manual_en_var.get()
        self._set_manual_controls_state(enabled)
        self.send_ctrl_packet()

    def apply_axis_settings(self):
        try:
            ts = float(self.timescale_var.get().strip())
            ymin = float(self.ylim_min_var.get().strip())
            ymax = float(self.ylim_max_var.get().strip())
        except ValueError:
            messagebox.showwarning("Invalid Input", "Enter numeric values for timescale and Y-axis limits.")
            return

        if ts <= 0.05:
            messagebox.showwarning("Invalid Timescale", "Timescale must be greater than 0.05 s.")
            return
        if ymin >= ymax:
            messagebox.showwarning("Invalid Y Range", "Y Min must be less than Y Max.")
            return

        self.timescale_s = ts
        self._ylim_min = ymin
        self._ylim_max = ymax
        self.manual_ylim = True
        self._last_draw_time = 0.0

    def enable_auto_ylim(self):
        self.manual_ylim = False
        self._ylim_min = -25.0
        self._ylim_max = 25.0
        self.ylim_min_var.set("-25.0")
        self.ylim_max_var.set("25.0")
        self._last_draw_time = 0.0

    def toggle_measurement(self):
        if not self.measuring:
            self.meas_x = TiltMeasurement()
            self.meas_y = TiltMeasurement()
            self.measuring = True
            self.timed_measurement = False
            self.meas_end_mono = None
            self.meas_btn.config(text="Stop Measurement")
            self.meas_status_var.set("Meas: Recording (n=0)")
            self._refresh_measurement_labels()
        else:
            self.measuring = False
            self.timed_measurement = False
            self.meas_end_mono = None
            self.meas_btn.config(text="Start Measurement")
            self.meas_status_var.set(f"Meas: Done (n={self.meas_x.count})")

    def start_timed_measurement(self):
        # Ensure live plotting is active so the completed measurement matches the displayed graph
        if self.paused:
            self.paused = False
            self.pause_btn.config(text="Pause Plot")

        duration = max(0.05, float(self.timescale_s))
        self.meas_x = TiltMeasurement()
        self.meas_y = TiltMeasurement()
        self.measuring = True
        self.timed_measurement = True
        self.meas_end_mono = time.monotonic() + duration
        self.meas_btn.config(text="Stop Measurement")
        self.meas_status_var.set(f"Meas: Timed {duration:.1f}s (n=0)")
        self._refresh_measurement_labels()

    def reset_measurement(self):
        self.measuring = False
        self.timed_measurement = False
        self.meas_end_mono = None
        self.meas_x = TiltMeasurement()
        self.meas_y = TiltMeasurement()
        self.meas_btn.config(text="Start Measurement")
        self.meas_status_var.set("Meas: Idle (n=0)")
        self._refresh_measurement_labels()

    def _refresh_measurement_labels(self):
        def fmt_axis(label: str, m: TiltMeasurement) -> str:
            if m.count == 0:
                return f"{label}  avg:--  min:--  max:--  sd:--      rmsΔ:--"
            return (
                f"{label}  avg:{m.mean:+6.2f}  min:{m.min_val:+6.2f}  max:{m.max_val:+6.2f}  "
                f"sd:{m.std:7.4f}  rmsΔ:{m.rms_diff:7.4f}"
            )

        self.meas_x_var.set(fmt_axis("X", self.meas_x))
        self.meas_y_var.set(fmt_axis("Y", self.meas_y))
        if self.measuring:
            if self.timed_measurement and self.meas_end_mono is not None:
                rem = max(0.0, self.meas_end_mono - time.monotonic())
                self.meas_status_var.set(f"Meas: Timed {rem:.1f}s left (n={self.meas_x.count})")
            else:
                self.meas_status_var.set(f"Meas: Recording (n={self.meas_x.count})")

    def _draw_window(self, t_win, x_win, y_win, sa_win, sb_win):
        self.line_x.set_data(t_win, x_win)
        self.line_y.set_data(t_win, y_win)
        self.line_sa.set_data(t_win, sa_win)
        self.line_sb.set_data(t_win, sb_win)

        x_hi = max(t_win[-1], t_win[0] + 0.1)
        x_lo = max(t_win[0], x_hi - self.timescale_s)
        self.ax_tilt.set_xlim(x_lo, x_hi)
        self.ax_tilt.set_ylim(self._ylim_min, self._ylim_max)
        self.canvas.draw_idle()

    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if "COM3" in ports:
            self.port_var.set("COM3")
        elif ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.running:
            self.disconnect()
        else:
            self.connect()

    def connect(self):
        port = self.port_var.get()
        baud = self.baud_var.get()
        if not port:
            messagebox.showwarning("No Port", "Select a serial port first.")
            return

        try:
            self.ser = serial.Serial(port, baudrate=baud, timeout=0.05, write_timeout=0.05)
        except serial.SerialException as exc:
            messagebox.showerror("Connection Error", f"Could not open {port}:\n{exc}")
            return

        self.running = True
        self.conn_status_var.set(f"Connected ({port})")
        self.connect_btn.config(text="Disconnect")
        self.rx_thread = threading.Thread(target=self._rx_worker, daemon=True)
        self.rx_thread.start()

    def disconnect(self):
        self.running = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except serial.SerialException:
                pass
        self.ser = None
        self.conn_status_var.set("Disconnected")
        self.connect_btn.config(text="Connect")

    def send_ctrl_packet(self):
        """Sends 17-byte frame: [0x05][Kp][Ki][Kd][IntLim][OpMode][ServoA][ServoB][ManualEn][0xFA]"""
        if not (self.ser and self.ser.is_open):
            return

        try:
            kp = max(0, min(65535, int(self.kp_x10_var.get())))
            ki = max(0, min(65535, int(self.ki_x10_var.get())))
            kd = max(0, min(65535, int(self.kd_x10_var.get())))
            ilim = max(0, min(65535, int(self.intlim_x10_var.get())))
            opm = max(0, min(65535, int(self.opmode_var.get())))
            sa = max(SERVO_A_MIN, min(SERVO_A_MAX, int(self.servoa_var.get())))
            sb = max(SERVO_B_MIN, min(SERVO_B_MAX, int(self.servob_var.get())))
            man_en = 1 if self.manual_en_var.get() else 0
        except (tk.TclError, ValueError):
            return

        pkt = struct.pack("<B7HBB", CTRL_SOF, kp, ki, kd, ilim, opm, sa, sb, man_en, CTRL_EOF)
        try:
            self.ser.write(pkt)
        except serial.SerialException as exc:
            self.conn_status_var.set(f"Write Error: {exc}")

    def center_servos(self):
        self.servoa_var.set(SERVO_A_MID)
        self.servob_var.set(SERVO_B_MID)
        self.send_ctrl_packet()

    def reset_defaults(self):
        self.kp_x10_var.set(240)
        self.ki_x10_var.set(1700)
        self.kd_x10_var.set(7)
        self.intlim_x10_var.set(7000)
        self.opmode_var.set(0)
        self.send_ctrl_packet()

    def _rx_worker(self):
        """Reads 15-byte telemetry packets:
        [0x03][X:i16][Y:i16][Z:i16][ServoA:u16][ServoB:u16][State:u8][OpMode:i16][0xFC]"""
        buf = bytearray()
        while self.running and self.ser and self.ser.is_open:
            try:
                waiting = self.ser.in_waiting
                chunk = self.ser.read(waiting if waiting > 0 else 1)
            except serial.SerialException:
                break

            if not chunk:
                continue

            buf.extend(chunk)
            while len(buf) >= TELEM_LEN:
                if buf[0] != TELEM_SOF:
                    del buf[0]
                    continue

                if buf[TELEM_LEN - 1] != TELEM_EOF:
                    del buf[0]
                    continue

                frame = bytes(buf[:TELEM_LEN])
                del buf[:TELEM_LEN]

                _, x_cd, y_cd, z_cd, sa, sb, st, opm, _ = struct.unpack("<BhhhHHBhB", frame)
                now = time.monotonic() - self.t0
                sample = (now, x_cd / 100.0, y_cd / 100.0, z_cd / 100.0, sa, sb, st, opm)

                try:
                    self.telem_queue.put_nowait(sample)
                except queue.Full:
                    try:
                        self.telem_queue.get_nowait()
                        self.telem_queue.put_nowait(sample)
                    except queue.Empty:
                        pass

    def _update_plots(self):
        now_mono = time.monotonic()
        dt_rate = now_mono - self.last_rate_time
        if dt_rate >= 1.0:
            hz = (self.pkt_count - self.last_rate_pkts) / dt_rate
            self.rate_var.set(f"Rate: {hz:.1f} Hz")
            self.last_rate_time = now_mono
            self.last_rate_pkts = self.pkt_count

        drained = 0
        new_samples = False
        timed_completed = False

        with self.data_lock:
            while drained < 200:
                try:
                    t_s, x_deg, y_deg, z_deg, sa, sb, st, opm = self.telem_queue.get_nowait()
                except queue.Empty:
                    break

                drained += 1
                new_samples = True
                self.pkt_count += 1
                self.latest_state = st
                self.latest_opmode = opm
                self.log_rows.append((t_s, x_deg, y_deg, z_deg, sa, sb, st, opm))

                if self.measuring:
                    self.meas_x.add(x_deg)
                    self.meas_y.add(y_deg)

                if not self.paused:
                    self.time_buf.append(t_s)
                    self.xtilt_buf.append(x_deg)
                    self.ytilt_buf.append(y_deg)
                    self.ztilt_buf.append(z_deg)
                    self.servoa_buf.append(sa)
                    self.servob_buf.append(sb)

                    if not self.manual_ylim:
                        peak = max(abs(x_deg), abs(y_deg), 5.0)
                        if peak + 2.0 > self._ylim_max:
                            self._ylim_max = peak + 2.0
                            self._ylim_min = -self._ylim_max

            if self.measuring and self.timed_measurement and self.meas_end_mono is not None:
                if now_mono >= self.meas_end_mono:
                    self.measuring = False
                    self.timed_measurement = False
                    self.meas_end_mono = None
                    self.paused = True
                    timed_completed = True

            has_data = bool(self.time_buf)
            if has_data:
                latest_x = self.xtilt_buf[-1]
                latest_y = self.ytilt_buf[-1]
                latest_sa = self.servoa_buf[-1]
                latest_sb = self.servob_buf[-1]

                t_latest = self.time_buf[-1]
                cutoff = t_latest - self.timescale_s
                start_idx = 0
                for i, tv in enumerate(self.time_buf):
                    if tv >= cutoff:
                        start_idx = i
                        break

                t_win = list(self.time_buf)[start_idx:]
                x_win = list(self.xtilt_buf)[start_idx:]
                y_win = list(self.ytilt_buf)[start_idx:]
                sa_win = list(self.servoa_buf)[start_idx:]
                sb_win = list(self.servob_buf)[start_idx:]
                self._last_plot_data = (t_win, x_win, y_win, sa_win, sb_win)

        if timed_completed:
            self.pause_btn.config(text="Resume Plot")
            self.meas_btn.config(text="Start Measurement")
            self.meas_status_var.set(f"Meas: Done (timed, n={self.meas_x.count})")
            self._refresh_measurement_labels()
            if self._last_plot_data is not None:
                self._draw_window(*self._last_plot_data)
                self._last_draw_time = now_mono

        if new_samples and has_data:
            st_txt = STATE_NAMES.get(self.latest_state, f"State {self.latest_state}")
            self.board_state_var.set(f"State: {st_txt}")
            self.board_opmode_var.set(f"Echoed OpMode: {self.latest_opmode}")
            self.readout_var.set(
                f"X: {latest_x:+6.2f}°   Y: {latest_y:+6.2f}°   "
                f"Servo A: {latest_sa:4d} µs   Servo B: {latest_sb:4d} µs"
            )
            if self.measuring:
                self._refresh_measurement_labels()

            if not self.paused and (now_mono - self._last_draw_time) >= 0.20:
                self._last_draw_time = now_mono
                self._draw_window(t_win, x_win, y_win, sa_win, sb_win)

        self.root.after(50, self._update_plots)

    def toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.config(text="Resume Plot" if self.paused else "Pause Plot")

    def clear_plot(self):
        with self.data_lock:
            self.time_buf.clear()
            self.xtilt_buf.clear()
            self.ytilt_buf.clear()
            self.ztilt_buf.clear()
            self.servoa_buf.clear()
            self.servob_buf.clear()
            self.log_rows.clear()
            self._last_plot_data = None
            self.t0 = time.monotonic()

        self.line_x.set_data([], [])
        self.line_y.set_data([], [])
        self.line_sa.set_data([], [])
        self.line_sb.set_data([], [])
        self.canvas.draw_idle()

    def export_csv(self):
        with self.data_lock:
            rows = list(self.log_rows)

        if not rows:
            messagebox.showinfo("No Data", "No telemetry samples captured yet.")
            return

        path = filedialog.asksaveasfilename(
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")],
            initialfile="platform_telemetry.csv",
        )
        if not path:
            return

        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(
                [
                    "time_s",
                    "x_tilt_deg",
                    "y_tilt_deg",
                    "z_tilt_deg",
                    "servo_a_us",
                    "servo_b_us",
                    "state",
                    "op_mode",
                ]
            )
            writer.writerows(rows)

        messagebox.showinfo("Exported", f"Saved {len(rows)} samples to:\n{path}")

    def on_close(self):
        self.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    app_root = tk.Tk()
    PlatformControlGUI(app_root)
    app_root.mainloop()