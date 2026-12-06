/*
 * Self-Levelling.c
 *
 * Created: 01/12/2026 15:59:49
 * Author : JAHurton
 */ 

#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include "drivers/UART0.h"
#include "drivers/GPIO.h"

int main(void) {
	UART_init(57600);
	led0_init();
	servo_pwm_init();

	const uint16_t targets_us[] = { 1800U, 1200U, 1500U };
	const uint8_t num_targets = sizeof(targets_us) / sizeof(targets_us[0]);
	uint8_t target_idx = 0;

	/* 20 ms tick, 10 us per tick -> 500 us/s slew rate */
	const uint16_t step_us = 10U;
	uint16_t ms_since_led = 0U;
	uint16_t ms_since_uart = 0U;

	UART_puts("Speed ramp test started\r\n");

	while (1) {
		bool reached = servo_a_step_toward(targets_us[target_idx], step_us);
		if (reached) {
			target_idx++;
			if (target_idx >= num_targets) {
				target_idx = 0;
			}
		}

		_delay_ms(20);
		ms_since_led += 20U;
		ms_since_uart += 20U;

		if (ms_since_led >= 500U) {
			led0_toggle();
			ms_since_led = 0U;
		}

		if (ms_since_uart >= 100U) {
			UART_puts("target=");
			UART_put_int32(targets_us[target_idx]);
			UART_puts(" cur_us=");
			UART_put_int32(servo_a_get_us());
			UART_puts(" OCR1A=");
			UART_put_int32(OCR1A);
			UART_puts("\r\n");
			ms_since_uart = 0U;
		}
	}
}