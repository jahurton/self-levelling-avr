/*
 * UART0.c
 *
 * Created: 05/12/2026 17:59:43
 *  Author: JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include "UART0.h"
#include <avr/io.h>

/* Initialize USART0 at the requested baud rate (e.g., 115200) */
void UART_init(uint32_t baud) {
	/* Calculate baud-rate prescaler for 2x asynchronous mode (divisor = 8 instead of 16) */
	uint16_t ubrr = (uint16_t)((F_CPU / (8UL * baud)) - 1UL);

	/* Load the 12-bit prescaler into high and low baud-rate registers */
	UBRR0H = (uint8_t)(ubrr >> 8);
	UBRR0L = (uint8_t)(ubrr & 0xFF);

	/* Enable double-speed mode to reduce baud error at 115200 bps on a 16 MHz clock */
	UCSR0A = (1 << U2X0);

	/* Enable both receiver (RXEN0) and transmitter (TXEN0) on USART0 */
	UCSR0B = (1 << RXEN0) | (1 << TXEN0);

	/* Set frame format to 8 data bits, no parity, 1 stop bit (8-N-1) */
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

/* Send a single character over UART0 (blocks until TX buffer is free) */
void UART_putc(char c) {
	/* Wait until UDRE0 is set, meaning UDR0 can accept a new byte to transmit */
	while (!(UCSR0A & (1 << UDRE0))) {
		/* Busy-wait for empty transmit buffer */
	}

	/* Writing to UDR0 starts shifting the byte out on TXD0 (PD1) */
	UDR0 = (uint8_t)c;
}

/* Send a null-terminated text string over UART0 */
void UART_puts(const char *str) {
	/* Walk through characters until the null terminator '\0' */
	while (*str) {
		UART_putc(*str++);
	}
}

/* Convert a signed 32-bit integer to decimal text and send it over UART0 */
void UART_put_int32(int32_t val) {
	char buf[12];  /* Enough space for '-' + up to 10 digits + safety margin */
	uint8_t i = 0;

	if (val < 0) {
		UART_putc('-');
		/* Convert magnitude to unsigned safely (handles -2147483648 without overflow) */
		uint32_t uval = (uint32_t)(-(val + 1)) + 1U;

		/* Extract digits in reverse order (least significant digit first) */
		do {
			buf[i++] = (char)('0' + (uval % 10U));
			uval /= 10U;
		} while (uval > 0U);
		} 
	else {
		uint32_t uval = (uint32_t)val;

		/* Extract digits in reverse order (least significant digit first) */
		do {
			buf[i++] = (char)('0' + (uval % 10U));
			uval /= 10U;
		} while (uval > 0U);
	}

	/* Print digits back in ltr order */
	while (i > 0) {
		UART_putc(buf[--i]);
	}
}

/* Return true if at least one unread byte has arrived in the RX buffer */
uint8_t UART_available(void) {
	/* RXC0 is set by hardware when unread data is sitting in the receive FIFO */
	return (UCSR0A & (1 << RXC0)) != 0 ? 1 : 0;
}

/* Read and return the next received byte (blocks until a byte arrives) */
char UART_getc(void) {
	/* Wait until a byte arrives over RXD0 (PD0) */
	while (!UART_available()) {
		/* Busy-wait for incoming byte */
	}

	/* Reading UDR0 pops the received byte from the hardware buffer */
	return (char)UDR0;
}

void send_int16_le(int16_t v) {
	uint16_t u = (uint16_t)v;
	UART_putc((char)(u & 0xFFU));
	UART_putc((char)((u >> 8) & 0xFFU));
}

void send_tilt_frame(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg) {
	UART_putc((char)0x03U);
	send_int16_le(x_cdeg);
	send_int16_le(y_cdeg);
	send_int16_le(z_cdeg);
	UART_putc((char)system_status);
	UART_putc((char)0xFCU);
}