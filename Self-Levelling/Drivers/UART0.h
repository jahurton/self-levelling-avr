/*
 * UART0.h
 *
 * Created: 05/12/2026 17:59:53
 *  Author: JAHurton
 */ 


#ifndef UART0_H
#define UART0_H

#include <stdint.h>
#include <stdbool.h>

/* Initialize USART0 at the requested baud rate (e.g., 115200) */
void uart0_init(uint32_t baud);

/* Send a single character over UART0 (blocks until TX buffer is free) */
void uart0_putc(char c);

/* Send a null-terminated text string over UART0 */
void uart0_puts(const char *str);

/* Convert a signed 32-bit integer to decimal text and send it over UART0 */
void uart0_put_int32(int32_t val);

/* Return true if at least one unread byte has arrived in the RX buffer */
bool uart0_available(void);

/* Read and return the next received byte (blocks until a byte arrives) */
char uart0_getc(void);

#endif /* UART0_H */