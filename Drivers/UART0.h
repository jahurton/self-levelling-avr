/*
 * UART0.h
 *
 * Created: 05/12/2026 17:59:53
 *  Author: JAHurton
 */ 


#ifndef UART0_H
#define UART0_H

#include <stdint.h>

/*
typedef enum {
	STATUS_INITIALIZING = 0,
	STATUS_IDLE = 1,
	STATUS_RUNNING = 2,
	STATUS_STOP_USER = 3,
	STATUS_STOP_FAULT = 4
} system_status_t;
system_status_t system_status;
*/
int system_status;

/* Initialize USART0 at the requested baud rate (e.g., 57600) */
void UART_init(uint32_t baud);

/* Send a single character over UART0 (blocks until TX buffer is free) */
void UART_putc(char c);

/* Send a null-terminated text string over UART0 */
void UART_puts(const char *str);

/* Convert a signed 32-bit integer to decimal text and send it over UART0 */
void UART_put_int32(int32_t val);

/* Return true if at least one unread byte has arrived in the RX buffer */
uint8_t UART_available(void);

/* Read and return the next received byte (blocks until a byte arrives) */
char UART_getc(void);

//void send_int16_le(int16_t v);

//void send_tilt_frame(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg);

#endif /* UART0_H */