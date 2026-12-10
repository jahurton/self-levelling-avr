/*
 * UART0.c
 *
 * Created: 05/12/2026 17:59:43
 *  Author: JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include "UART0.h"

#define RX_BUF_SIZE  64U                    /* Must be a power of 2 */
#define RX_BUF_MASK  (RX_BUF_SIZE - 1U)
#define CTRL_SOF  0x05U
#define CTRL_EOF  0xFAU
#define CTRL_LEN  17U



static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint8_t rx_head = 0U;
static volatile uint8_t rx_tail = 0U;

/* Fires only when a byte finishes arriving in UDR0 (0 CPU load when idle) */
ISR(USART0_RX_vect) {
	uint8_t byte = UDR0;
	uint8_t next_head = (uint8_t)((rx_head + 1U) & RX_BUF_MASK);
	if (next_head != rx_tail) {
		rx_buf[rx_head] = byte;
		rx_head = next_head;
	}
}

static uint8_t rx_pop(uint8_t *out_byte) {
	if (rx_head == rx_tail) {
		return 0U;
	}
	*out_byte = rx_buf[rx_tail];
	rx_tail = (uint8_t)((rx_tail + 1U) & RX_BUF_MASK);
	return 1U;
}

static void send_uint16_le(uint16_t u) {
	UART_putc((char)(u & 0xFFU));
	UART_putc((char)((u >> 8) & 0xFFU));
}

static void send_int16_le(int16_t v) {
	send_uint16_le((uint16_t)v);
}

void UART_init(uint32_t baud) {
	/* Double-speed async mode (U2X0 = 1) for lower baud error at 16 MHz */
	uint16_t ubrr = (uint16_t)((F_CPU / (8UL * baud)) - 1UL);

	UCSR0A = (1 << U2X0);
	UBRR0H = (uint8_t)(ubrr >> 8);
	UBRR0L = (uint8_t)(ubrr & 0xFFU);

	/* 8 data bits, no parity, 1 stop bit (8N1) */
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);

	/* Enable TX, RX, and RX Complete Interrupt */
	UCSR0B = (1 << TXEN0) | (1 << RXEN0) | (1 << RXCIE0);
}

void UART_putc(char c) {
	uint16_t timeout = 5000U;   /* ~2-3 ms max at 16 MHz */
	while (((UCSR0A & (1 << UDRE0)) == 0U) && (--timeout > 0U)) { }
	if (timeout > 0U) {
		UDR0 = (uint8_t)c;
	}
}

void UART_send_telemetry(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg,
uint16_t servo_a, uint16_t servo_b,
uint8_t state, int16_t op_mode) {
	UART_putc((char)0x03U);
	send_int16_le(x_cdeg);
	send_int16_le(y_cdeg);
	send_int16_le(z_cdeg);
	send_uint16_le(servo_a);
	send_uint16_le(servo_b);
	UART_putc((char)state);
	send_int16_le(op_mode);
	UART_putc((char)0xFCU);
}

uint8_t UART_poll_command(uart_cmd_t *out_cmd)
{
	static uint8_t pkt[CTRL_LEN];
	static uint8_t pkt_idx = 0U;

	uint8_t b;

	out_cmd->valid = 0U;

	while (rx_pop(&b))
	{
		/* Wait for start-of-frame */
		if (pkt_idx == 0U)
		{
			if (b == CTRL_SOF)
			{
				pkt[pkt_idx++] = b;
			}
			continue;
		}

		pkt[pkt_idx++] = b;

		/* Complete packet received */
		if (pkt_idx >= CTRL_LEN)
		{
			pkt_idx = 0U;

			/* Validate end-of-frame */
			if (pkt[CTRL_LEN - 1U] != CTRL_EOF)
			{
				continue;
			}

			/* Decode little-endian uint16 values */
			out_cmd->kp =
			(uint16_t)pkt[1] |
			((uint16_t)pkt[2] << 8);

			out_cmd->ki =
			(uint16_t)pkt[3] |
			((uint16_t)pkt[4] << 8);

			out_cmd->kd =
			(uint16_t)pkt[5] |
			((uint16_t)pkt[6] << 8);

			out_cmd->int_limit =
			(uint16_t)pkt[7] |
			((uint16_t)pkt[8] << 8);

			out_cmd->op_mode =
			(uint16_t)pkt[9] |
			((uint16_t)pkt[10] << 8);

			out_cmd->servo_a =
			(uint16_t)pkt[11] |
			((uint16_t)pkt[12] << 8);

			out_cmd->servo_b =
			(uint16_t)pkt[13] |
			((uint16_t)pkt[14] << 8);
			
			out_cmd->manual_en = (uint8_t)pkt[15];

			out_cmd->valid = 1U;

			return 1U;
		}
	}

	return 0U;
}