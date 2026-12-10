/*
 * UART0.h
 *
 * Created: 05/12/2026 17:59:53
 *  Author: JAHurton
 */ 


#ifndef UART0_H_
#define UART0_H_

#include <stdint.h>

/* Initializes USART0 at the specified baud rate (e.g., 57600) and enables RX IRQ */
void UART_init(uint32_t baud);

/* Blocking single-byte transmit */
void UART_putc(char c);

/* Sends the 14-byte Data Visualizer telemetry packet:
 * [0x03] [X_cdeg:i16] [Y_cdeg:i16] [Z_cdeg:i16] [ServoA:u16] [ServoB:u16] [State:u8] [OpMode:i16] [0xFC] */
void UART_send_telemetry(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg,
                         uint16_t servo_a, uint16_t servo_b,
                         uint8_t state, int16_t op_mode);

typedef struct {
	uint16_t kp;
	uint16_t ki;
	uint16_t kd;
	uint16_t int_limit;
	uint16_t op_mode;
	uint16_t servo_a;
	uint16_t servo_b;
	uint8_t  manual_en;
	uint8_t valid;
} uart_cmd_t;

void UART_init(uint32_t baud);

uint8_t UART_poll_command(uart_cmd_t *out_cmd);

#endif /* UART0_H_ */