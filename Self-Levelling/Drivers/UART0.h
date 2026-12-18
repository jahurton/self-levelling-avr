/*
 * UART0.h  -  serial link to the PC dashboard (USART0).
 *
 * The microcontroller sends a "telemetry" frame to the PC every
 * 10 ms and receives "command" frames from it. Both are fixed-length binary
 * frames with a start marker and an end marker. All 16-bit values are sent
 * little-endian, i.e. LOW byte first, which is the AVR's native byte order.
 *
 * TELEMETRY frame, MCU -> PC, 15 bytes (the 0x03 ... 0xFC markers are those of
 * the Atmel Data Visualizer stream format):
 *   [0x03] [Roll_cdeg:i16] [Pitch_cdeg:i16] [Yaw_cdeg:i16]
 *          [ServoA_us:u16] [ServoB_us:u16] [State:u8] [OpMode:u16] [0xFC]
 *   Angles are centi-degrees (degrees x 100, so 12.34 deg is 1234).
 *   Roll / pitch / yaw were called X / Y / Z in earlier versions; the bytes
 *   on the wire are unchanged. State is the control state number (0xFF = the
 *   IMU could not be read this tick). OpMode is just echoed back.
 *
 * COMMAND frame, PC -> MCU, 17 bytes:
 *   [0x05] [kp:u16] [ki:u16] [kd:u16] [int_limit:u16] [op_mode:u16]
 *          [servo_a_us:u16] [servo_b_us:u16] [manual_en:u8] [0xFA]
 *   The gains and the integral limit are sent multiplied by 10 (240 means
 *   24.0). servo_a / servo_b are pulse widths in microseconds; manual_en
 *   non-zero means manual mode.
 */

#ifndef UART0_H_
#define UART0_H_

#include <stdint.h>

/* Frame markers and lengths. */
#define TX_FRAME_SOF   0x03U
#define TX_FRAME_EOF   0xFCU
/* FIXED: Telemetry frame length is 15 bytes; the old comment said 14. */
#define TX_FRAME_LEN   15U
#define RX_FRAME_SOF   0x05U
#define RX_FRAME_EOF   0xFAU
#define RX_FRAME_LEN   17U

/* One telemetry sample. */
typedef struct {
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    uint16_t servo_a_us;
    uint16_t servo_b_us;
    uint8_t  state;
    uint16_t op_mode;
} telemetry_t;

/* A decoded command frame from the dashboard (raw wire values, not scaled). */
typedef struct {
    uint16_t kp;
    uint16_t ki;
    uint16_t kd;
    uint16_t int_limit;
    uint16_t op_mode;
    uint16_t servo_a;
    uint16_t servo_b;
    uint8_t  manual_en;
} uart_cmd_t;

/* Initialises USART0 at the given baud rate (e.g. 57600), 8N1, and enables the
 * receive interrupt. */
void UART_init(uint32_t baud);

/* Queues one telemetry frame for transmission and returns immediately; the
 * bytes are sent in the background by an interrupt. If there is no room for the
 * whole frame it is dropped (never half a frame). */
void UART_send_telemetry(const telemetry_t *t);

/* Waits (with a timeout) until everything queued has really left the UART.
 * Call it before going to sleep. */
void UART_flush(void);

/* Non-blocking parser: processes the bytes received so far; returns 1 and
 * fills *out_cmd when a complete, correctly framed command has arrived,
 * otherwise 0. It keeps a half-received frame between calls, so it can be
 * called every tick. */
uint8_t UART_poll_command(uart_cmd_t *out_cmd);

#endif /* UART0_H_ */
