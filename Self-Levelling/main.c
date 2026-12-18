/*
 * main.c  -  Self-levelling platform
 *
 * Created: 01/12/2026 15:59:49
 * Author : JAHurton
 *
 * PROGRAM OVERVIEW: a self-levelling platform. An MPU-6050
 * gyro/accelerometer measures tilt and a PID controller moves two servos to
 * keep the platform level. Every 10 ms (100 Hz) the main loop reads the
 * sensor, filters it, runs the controller, sends telemetry over UART and
 * handles commands from a PC dashboard. After 5 s without movement the MCU
 * enters a low-power sleep and wakes on button press or movement. 
 *
 *
 * Top-level application: state machine, tilt estimation and the 10 ms
 * control loop. The hardware drivers live in the "drivers" folder.
 *
 *
 * EXPLANATION - FILE LAYOUT:
 *   main.c            state machine, tilt estimation, main loop
 *   drivers/config.h  F_CPU (CPU clock), + other global config (none used)
 *   drivers/I2C.*     I2C driver
 *   drivers/MPU6050.* gyro / accelerometer driver
 *   drivers/SERVO.*   servo PWM driver (Timer1)
 *   drivers/GPIO.*    LED0 and SW0
 *   drivers/TICK.*    10 ms control tick (Timer2)
 *   drivers/POWER.*   low-power polling sleep
 *   drivers/CONTROL.* PID controller, hysteresis, stall detection
 *   drivers/UART0.*   serial link to the dashboard
 */

#include "drivers/config.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>

#include "drivers/GPIO.h"
#include "drivers/I2C.h"
#include "drivers/MPU6050.h"
#include "drivers/SERVO.h"
#include "drivers/TICK.h"
#include "drivers/POWER.h"
#include "drivers/CONTROL.h"
#include "drivers/UART0.h"

/* ------------------------------------------------------------------ tuning */

/* Complementary filter weight. After testing, only a very small compensation
 * from the accelerometer is needed to correct drift */
#define COMP_ALPHA               0.99f

/* Low-pass filter for the gyro rate */
#define RATE_LP_ALPHA            0.30f

/* Sign correction to servo direction, since they could not both be mounted the 
 * same way round  */
#define SERVO_ROLL_SIGN          (-1.0f)
#define SERVO_PITCH_SIGN         ( 1.0f)

/* Level offset in degrees: this was used early in the project to correct for
 * the IMU being mounted slightly crooked, but no longer needed */
#define ROLL_TRIM_DEG            0.0f
#define PITCH_TRIM_DEG           0.0f

/* Slew-rate limit: the servo pulse width may change by at most
 * 50 us per 10 ms tick (5000 us per second). This smooths the motion and
 * limits current spikes in the servos. */
#define MAX_SLEW_STEP_US         50U

/* Gentle start. For WAKE_RAMP_TICKS ticks (100 = 1 s) after (re)starting, 
 * the permitted servo speed ramps linearly from WAKE_RAMP_MIN_STEP_US 
 * (4 us per tick) up to MAX_SLEW_STEP_US. This prevents violent jerking
 * on power up or when waking from sleep */
#define WAKE_RAMP_TICKS          100U
#define WAKE_RAMP_MIN_STEP_US    4U

/* After 500 ticks (5 s) with both axes inside the hold band the
 * system goes to sleep (wake-up thresholds in POWER.c) */
#define SLEEP_INACTIVITY_TICKS   500U

/* Dashboard works in whole numbers, so every gain is sent multiplied by 10 
 * to allow one decimal place (a value of 240 means kp = 24.0) */
#define DASH_SCALE               10.0f

/* Flag for failed IMU read this tick */
#define STATE_IMU_FAULT          0xFFU

/* After this many ticks failed reading IMU, default to safe FAULT mode */
#define IMU_FAULT_CUT_TICKS      20U

/* ------------------------------------------------------------------ types */

/* State machine:
 * - CTRL_IDLE (0): power-up state, servos off until SW0 is pressed.
 * - CTRL_ACTIVE (1): self-levelling running.
 * - CTRL_MANUAL (2): dashboard sets the servo positions directly.
 * - CTRL_STOPPED_USER (3): SW0 pressed while active; servos off.
 * - CTRL_STOPPED_STALL (4): stall detected: servos off, LED0 on.
 * - CTRL_SLEEP (5): power-down sleep.
 * - CTRL_STOPPED_FAULT (6): IMU lost while active: servos off, LED0 on. */
typedef enum {
    CTRL_IDLE = 0U,
    CTRL_ACTIVE,
    CTRL_MANUAL,
    CTRL_STOPPED_USER,
    CTRL_STOPPED_STALL,
    CTRL_SLEEP,
    CTRL_STOPPED_FAULT
} ctrl_state_t;

/* Control loop data */
typedef struct {
    ctrl_state_t     state;
    ctrl_params_t    params;            // live, dashboard-editable settings

    float            gx_bias, gy_bias, gz_bias;			// gyro offsets (counts) 
    float            roll_deg, pitch_deg, yaw_deg;		// angle estimates        
    float            rate_roll_f, rate_pitch_f;			// low-pass filtered rates

    float            integ_roll_us, integ_pitch_us;		// PID integral terms
    uint8_t          hold_roll, hold_pitch;				// hysteresis flags
    uint16_t         target_roll_us, target_pitch_us;	// target servo pulse widths

    stall_detector_t stall;
    uint16_t         settled_ticks;     // how long both axes were in the hold band
    uint8_t          wake_ramp_ticks;   // soft-start counter, counts down to 0

    uint8_t          imu_ok;            // Successful IMU read flag
    uint8_t          i2c_fail_streak;   // consecutive failed reads (for recovery)
    uint8_t          imu_fault_ticks;   // consecutive failed reads (for safe state)
    uint16_t         manual_idle_ticks; // ticks since the last dashboard frame
} platform_t;

/* Polarity and servo range of the two axes. */
static const axis_cfg_t roll_cfg  = { SERVO_ROLL_SIGN,  SERVO_MID_US, SERVO_MIN_US, SERVO_MAX_US };
static const axis_cfg_t pitch_cfg = { SERVO_PITCH_SIGN, SERVO_MID_US, SERVO_MIN_US, SERVO_MAX_US };

/* ----------------------------------------------------------- state helpers */

/* Puts the controller into a clean starting condition */
static void control_reset(platform_t *s) {
    s->integ_roll_us   = 0.0f;
    s->integ_pitch_us  = 0.0f;
    s->hold_roll       = 0U;
    s->hold_pitch      = 0U;
    s->target_roll_us  = servo_get_us(SERVO_ROLL);
    s->target_pitch_us = servo_get_us(SERVO_PITCH);
    stall_reset(&s->stall, s->roll_deg, s->pitch_deg);
    s->settled_ticks   = 0U;
    s->wake_ramp_ticks = WAKE_RAMP_TICKS;
}

/* Reads the sensor and updates the angle estimate.
 *  gyro rate in deg/s = (raw - bias) / 131.
 *  rate_roll_f / rate_pitch_f: low-pass filtered rates for the D term.
 *  Complementary filter: new angle = alpha x (old angle + gyro rate x dt)
 *   + (1 - alpha) x accelerometer angle  */
static void imu_update(platform_t *s) {
    mpu6050_raw_t imu;

    s->imu_ok = mpu6050_read_raw(&imu);

    if (s->imu_ok) {
        s->i2c_fail_streak = 0U;
        s->imu_fault_ticks = 0U;

        float acc_roll_deg = 0.0f, acc_pitch_deg = 0.0f;
        mpu6050_accel_angles_deg(&imu, &acc_roll_deg, &acc_pitch_deg);

        float gx_dps = ((float)imu.gx - s->gx_bias) / GYRO_LSB_PER_DPS;
        float gy_dps = ((float)imu.gy - s->gy_bias) / GYRO_LSB_PER_DPS;
        float gz_dps = ((float)imu.gz - s->gz_bias) / GYRO_LSB_PER_DPS;

        // First-order low-pass filter: moves filtered alpha towards the new reading 
        s->rate_roll_f  += RATE_LP_ALPHA * (gx_dps - s->rate_roll_f);
        s->rate_pitch_f += RATE_LP_ALPHA * (gy_dps - s->rate_pitch_f);

        s->roll_deg  = COMP_ALPHA * (s->roll_deg  + gx_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_roll_deg;
        s->pitch_deg = COMP_ALPHA * (s->pitch_deg + gy_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_pitch_deg;

        // Keep the yaw angle inside -180 -> +180 deg 
        s->yaw_deg += gz_dps * TICK_DT_S;
        if (s->yaw_deg > 180.0f)       { s->yaw_deg -= 360.0f; }
        else if (s->yaw_deg < -180.0f) { s->yaw_deg += 360.0f; }
    } else {
        if (s->imu_fault_ticks < 255U) {
            s->imu_fault_ticks++;
        }
        s->i2c_fail_streak++;
		// If the read fails, the failure counters are updated; two in a row trigger I2C recovery.
        if (s->i2c_fail_streak >= 2U) {
            mpu6050_recover();
            s->i2c_fail_streak = 0U;
        }
    }
}

/* Safe state on sensor loss: before, the controller kept driving the
 * servos from stale angles when the IMU stopped answering.
 */
static void check_imu_fault(platform_t *s) {
    if ((s->state == CTRL_ACTIVE) && (s->imu_fault_ticks >= IMU_FAULT_CUT_TICKS)) {
        s->state = CTRL_STOPPED_FAULT;
        led0_on();
        servo_stop_all();
    }
}

/* SW0 toggles self-levelling ON / OFF. One press while ACTIVE stops the controller, 
 * a press in any other state triggers a clean start */
static void handle_button(platform_t *s) {
    if (!sw0_pressed_event()) {
        return;
    }

    if (s->state != CTRL_ACTIVE) {
        /* Clear fault LED state after manual resume */
        led0_off();
        s->state = CTRL_ACTIVE;
        control_reset(s);
    } else {
        s->state = CTRL_STOPPED_USER;
        servo_stop_all();
    }
}

/* Normally the servo target can move up to MAX_SLEW_STEP_US, but during start
 * or wake we ramp up to this to prevent jerking */
static uint16_t next_slew_step(platform_t *s) {
    uint16_t slew_step = MAX_SLEW_STEP_US;

    if (s->wake_ramp_ticks > 0U) {
        uint16_t elapsed = WAKE_RAMP_TICKS - s->wake_ramp_ticks;
        slew_step = (uint16_t)(WAKE_RAMP_MIN_STEP_US +
                    ((uint32_t)(MAX_SLEW_STEP_US - WAKE_RAMP_MIN_STEP_US) * elapsed) / WAKE_RAMP_TICKS);
        s->wake_ramp_ticks--;
    }
    return slew_step;
}

/* Closed-loop self-levelling (only in CTRL_ACTIVE). Sub-steps:
 * error calculation, hysteresis hold flags, settle timer for sleep, PID,
 * slew-limited servo drive, stall detection. */
static void run_active_control(platform_t *s, uint16_t slew_step) {
    // Error = how far the estimated angle is from level: the controller tries to bring it to zero
    float err_roll  = s->roll_deg  - ROLL_TRIM_DEG;
    float err_pitch = s->pitch_deg - PITCH_TRIM_DEG;

    // Hysteresis flag of each axis 1 means the axis is within deadband and the servo is left alone
    s->hold_roll  = update_hold(s->hold_roll,  err_roll);
    s->hold_pitch = update_hold(s->hold_pitch, err_pitch);

    // Count consecutive ticks in which both axes are idle: sleep after SLEEP_INACTIVITY_TICKS
    if (s->hold_roll && s->hold_pitch) {
        if (s->settled_ticks < SLEEP_INACTIVITY_TICKS) {
            s->settled_ticks++;
        }
    } else {
        s->settled_ticks = 0U;	// reset counter if any movement needed
    }

    if (s->settled_ticks >= SLEEP_INACTIVITY_TICKS) {
        s->state = CTRL_SLEEP;
        s->settled_ticks = 0U;
    }

    /* Only run the PID calculation when the axis is outside the deadband.
     * While holding, target is static, so the servo idles and integral doesn't increase */
    if (!s->hold_roll) {
        s->target_roll_us = axis_ctrl(&s->params, &roll_cfg, &s->integ_roll_us,
                                      err_roll, s->rate_roll_f, TICK_DT_S);
    }
    if (!s->hold_pitch) {
        s->target_pitch_us = axis_ctrl(&s->params, &pitch_cfg, &s->integ_pitch_us,
                                       err_pitch, s->rate_pitch_f, TICK_DT_S);
    }

    // Move each servo towards its target by at most slew_step us this tick
    servo_step_toward(SERVO_ROLL,  s->target_roll_us,  slew_step);
    servo_step_toward(SERVO_PITCH, s->target_pitch_us, slew_step);

    // Stall detection: looks for servo commands having no effect
    if (stall_update(&s->stall, s->roll_deg, s->pitch_deg, err_roll, err_pitch)) {
        s->state = CTRL_STOPPED_STALL;
        led0_on();
        servo_stop_all();
    }
}

/* Engages sleep mode. The function only returns on waking, then all control state is 
 * reset for a clean restart into ACTIVE mode */
static void go_to_sleep(platform_t *s) {
    // Make sure the final telemetry frame has  left the UART 
    UART_flush();

    wake_ref_t ref = { s->roll_deg, s->pitch_deg, s->gx_bias, s->gy_bias };
    power_polling_sleep(&ref, &s->roll_deg, &s->pitch_deg);

    s->state = CTRL_ACTIVE;
    control_reset(s);
    s->rate_roll_f  = 0.0f;
    s->rate_pitch_f = 0.0f;
}

/* EXPLANATION: Sends one telemetry frame to the dashboard. The frame is queued and 
 * sent in the background by an interrupt in UART0.c */
static void send_telemetry(const platform_t *s) {
    telemetry_t t;

    t.roll_cdeg  = (int16_t)(s->roll_deg  * 100.0f);
    t.pitch_cdeg = (int16_t)(s->pitch_deg * 100.0f);
    t.yaw_cdeg   = (int16_t)(s->yaw_deg   * 100.0f);
    t.servo_a_us = servo_get_us(SERVO_A);
    t.servo_b_us = servo_get_us(SERVO_B);
    t.state      = s->imu_ok ? (uint8_t)s->state : STATE_IMU_FAULT;
    t.op_mode    = s->params.op_mode;

    UART_send_telemetry(&t);
}

/* Processes command frames the dashboard sent since the previous tick. A command orders
 * new PID gains, the integral limit, the op mode, two manual servo positions and a "manual 
 * enable" flag. This function copies the values to parameters and switches ACTIVE/MANUAL */
static void apply_dashboard_commands(platform_t *s) {
    uart_cmd_t cmd;

    while (UART_poll_command(&cmd)) {
        ctrl_params_t *p = &s->params;

        s->manual_idle_ticks = 0U;

        p->kp_us_per_deg     = (float)cmd.kp        / DASH_SCALE;
        p->ki_us_per_deg_s   = (float)cmd.ki        / DASH_SCALE;
        p->kd_us_per_dps     = (float)cmd.kd        / DASH_SCALE;
        p->integral_limit_us = (float)cmd.int_limit / DASH_SCALE;
        p->op_mode           = cmd.op_mode;

        if (cmd.manual_en) {
            // Take the servo positions from the dashboard and enter manual mode
            p->manual_roll_us  = servo_clamp_us(cmd.servo_a);
            p->manual_pitch_us = servo_clamp_us(cmd.servo_b);
            s->state = CTRL_MANUAL;
        } else if (s->state == CTRL_MANUAL) {
            // Clean return to ACTIVE mode
            s->state = CTRL_ACTIVE;
            control_reset(s);
        }
    }
}

/* MPU6050 start-up check. Sensor needs about 100 ms after power-up before it answers.
 * Sets sensor configuration and returns 1 on success. */
static uint8_t init_imu(void) {
    for (uint8_t attempt = 0U; attempt < 5U; attempt++) {
        if (mpu6050_present() && mpu6050_configure()) {
            return 1U;
        }
        _delay_ms(50);
    }
    return 0U;
}

/* Fault indication for a missing sensor: stop the servos and blink LED0 */
static void fault_blink_forever(void) {
    servo_stop_all();
    for (;;) {
        led0_toggle();
        _delay_ms(100);
    }
}

/* ---------------------------------------------------------------- main loop */

int main(void) {
	// Initialisation of GPIO, servos, UART, I2C, tick, power
    wdt_disable(); // Make sure watchdog timer is not runnning from a previous instance
    led0_init();
    sw0_init();
    servo_pwm_init();
    UART_init(57600);
    i2c0_init_100k();
    tick_init();
    sei();

    if (!init_imu()) {
        fault_blink_forever();
    }
    _delay_ms(100);     // let the sensor and filter settle

    platform_t s = {
        .state           = CTRL_IDLE,
        .wake_ramp_ticks = WAKE_RAMP_TICKS
    };
    ctrl_params_init(&s.params);

    // Roll and pitch start values from the accelerometer
    {
        mpu6050_raw_t imu;
        if (mpu6050_read_raw(&imu)) {
            mpu6050_accel_angles_deg(&imu, &s.roll_deg, &s.pitch_deg);
        }
    }

    s.target_roll_us  = servo_get_us(SERVO_ROLL);
    s.target_pitch_us = servo_get_us(SERVO_PITCH);
    stall_reset(&s.stall, s.roll_deg, s.pitch_deg);

    led0_off();     // start-up finished

    // Main control loop every 10ms tick
    while (1) {
        // Sleep (idle) until the Timer2 tick, then clear the flag
        tick_wait();

        // Handle power-down sleep if started on the previous tick
        if (s.state == CTRL_SLEEP) {
            go_to_sleep(&s);
            // Force the next loop pass to run immediately
            tick_force();
            continue;
        }

        // Read the MPU-6050 and update complementary filter
        imu_update(&s);
        check_imu_fault(&s);

        // SW0 toggles self-levelling ON / OFF
        handle_button(&s);

        // Gentle wake-up
        uint16_t slew_step = next_slew_step(&s);

        // Manual direct servo positioning from the dashboard 
        if (s.state == CTRL_MANUAL) {
            servo_step_toward(SERVO_ROLL,  s.params.manual_roll_us,  slew_step);
            servo_step_toward(SERVO_PITCH, s.params.manual_pitch_us, slew_step);
        }

        /* Closed-loop self-levelling. If the sensor could not be read this
         * tick the step is skipped, so the servos hold their position
         * instead of reacting to stale data. */
        if ((s.state == CTRL_ACTIVE) && s.imu_ok) {
            run_active_control(&s, slew_step);
        }

        // Telemetry, then incoming dashboard commands
        send_telemetry(&s);
        apply_dashboard_commands(&s);
    }
}
