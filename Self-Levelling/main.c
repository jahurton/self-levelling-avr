/*
 * Self-Levelling.c
 *
 * Created: 01/12/2026 15:59:49
 * Author : JAHurton
 */ 

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include "drivers/uart0.h"

int main(void) {
	/* Start serial link at 115200 baud */
	uart0_init(115200);

	/* Print column headers once at startup for easy CSV plotting */
	uart0_puts("sample,pitch_mdeg,roll_mdeg,pwm_pitch_us,pwm_roll_us\r\n");

	int32_t sample = 0;

	while (1) {
		/* Placeholder values until IMU and servo drivers are wired into the loop */
		int32_t mock_pitch_mdeg = 0;
		int32_t mock_roll_mdeg  = 0;
		int32_t pwm_pitch_us    = 1500;
		int32_t pwm_roll_us     = 1500;

		/* Output one comma-separated telemetry row per cycle */
		uart0_put_int32(sample++);
		uart0_putc(',');
		uart0_put_int32(mock_pitch_mdeg);
		uart0_putc(',');
		uart0_put_int32(mock_roll_mdeg);
		uart0_putc(',');
		uart0_put_int32(pwm_pitch_us);
		uart0_putc(',');
		uart0_put_int32(pwm_roll_us);
		uart0_puts("\r\n");

		/* Pace loop at ~10 Hz for initial serial verification */
		_delay_ms(100);
	}
}