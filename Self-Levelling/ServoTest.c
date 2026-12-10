/*
 * ServoTest.c
 *
 * Created: 06/12/2026 22:47:24
 *  Author: JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>
#include "drivers/GPIO.h"
#include "drivers/UART0.h"

#define PROBE_START_US 1500U
#define PROBE_MIN_US   600U
#define PROBE_MAX_US   2200U
#define PROBE_STEP_US  1U      /* 5 us per 20 ms tick = 250 us/s (gentle probe rate) */

typedef enum {
	STATE_IDLE = 0,
	STATE_TEST_A_MIN,
	STATE_TEST_A_MAX,
	STATE_TEST_B_MIN,
	STATE_TEST_B_MAX,
	STATE_RESET
} system_state_t;
/*
ISR(PCINT0_vect) {
	if (!(PINB & (1 << PB7))) {
		sw0_press_pending = 1U;
	}
}
*/
static void led0_set(uint8_t on) {
	if (on) {
		PORTB |= (1 << PB5);
		} else {
		PORTB &= ~(1 << PB5);
	}
}

static void send_calibration_report(
uint16_t a_min_us,
uint16_t a_max_us,
uint16_t b_min_us,
uint16_t b_max_us
) {
	UART_puts("\r\n=== SERVO ENDPOINT REPORT ===\r\n");
	UART_puts("A_MIN_US=");
	UART_put_int32((int32_t)a_min_us);
	UART_puts(" A_MAX_US=");
	UART_put_int32((int32_t)a_max_us);
	UART_puts(" | B_MIN_US=");
	UART_put_int32((int32_t)b_min_us);
	UART_puts(" B_MAX_US=");
	UART_put_int32((int32_t)b_max_us);
	UART_puts("\r\nResetting via WDT...\r\n");
}

int ServoTest(void) {
	MCUSR &= ~(1 << WDRF);
	wdt_disable();

	UART_init(57600);
	led0_init();
	servo_pwm_init();
	sw0_init();

	servo_a_stop();
	servo_b_stop();
	led0_set(0U);

	sei();

	system_state_t state = STATE_IDLE;
	uint8_t motor_a_active = 0U;
	uint8_t motor_b_active = 0U;

	uint16_t a_min_us = PROBE_START_US;
	uint16_t a_max_us = PROBE_START_US;
	uint16_t b_min_us = PROBE_START_US;
	uint16_t b_max_us = PROBE_START_US;

	uint16_t debounce_ms = 0U;
	uint16_t log_ms = 0U;

	UART_puts("IDLE: Motors OFF. Press SW0 to begin TEST_A_MIN (1500 -> 600us).\r\n");

	while (1) {
		if (debounce_ms >= 20U) {
			debounce_ms -= 20U;
			} else {
			debounce_ms = 0U;
		}

		uint8_t pressed = 0U;
		if (sw0_press_pending) {
			cli();
			sw0_press_pending = 0U;
			sei();

			if (debounce_ms == 0U) {
				debounce_ms = 200U;
				pressed = 1U;
			}
		}

		if (pressed) {
			if (state == STATE_IDLE) {
				servo_b_stop();
				motor_b_active = 0U;
				motor_a_active = 1U;
				servo_a_set_us(PROBE_START_US);
				state = STATE_TEST_A_MIN;
				UART_puts("TEST_A_MIN: stepping A toward 600us. Press SW0 on slip/grind.\r\n");
				} else if (state == STATE_TEST_A_MIN) {
				a_min_us = servo_a_get_us();
				servo_a_stop();
				motor_a_active = 0U;
				servo_a_set_us(PROBE_START_US);
				motor_a_active = 1U;
				state = STATE_TEST_A_MAX;
				UART_puts("Recorded A_MIN_US=");
				UART_put_int32((int32_t)a_min_us);
				UART_puts(". Starting TEST_A_MAX (1500 -> 2200us).\r\n");
				} else if (state == STATE_TEST_A_MAX) {
				a_max_us = servo_a_get_us();
				servo_a_stop();
				motor_a_active = 0U;
				servo_b_set_us(PROBE_START_US);
				motor_b_active = 1U;
				state = STATE_TEST_B_MIN;
				UART_puts("Recorded A_MAX_US=");
				UART_put_int32((int32_t)a_max_us);
				UART_puts(". Starting TEST_B_MIN (1500 -> 600us).\r\n");
				} else if (state == STATE_TEST_B_MIN) {
				b_min_us = servo_b_get_us();
				servo_b_stop();
				motor_b_active = 0U;
				servo_b_set_us(PROBE_START_US);
				motor_b_active = 1U;
				state = STATE_TEST_B_MAX;
				UART_puts("Recorded B_MIN_US=");
				UART_put_int32((int32_t)b_min_us);
				UART_puts(". Starting TEST_B_MAX (1500 -> 2200us).\r\n");
				} else if (state == STATE_TEST_B_MAX) {
				b_max_us = servo_b_get_us();
				servo_b_stop();
				motor_b_active = 0U;
				state = STATE_RESET;
				UART_puts("Recorded B_MAX_US=");
				UART_put_int32((int32_t)b_max_us);
				UART_puts(".\r\n");
			}
		}

		if (state == STATE_TEST_A_MIN) {
			if (servo_a_step_toward(PROBE_MIN_US, PROBE_STEP_US)) {
				a_min_us = servo_a_get_us();
				servo_a_stop();
				motor_a_active = 0U;
				servo_a_set_us(PROBE_START_US);
				motor_a_active = 1U;
				state = STATE_TEST_A_MAX;
				UART_puts("Hit 600us floor without press; A_MIN_US=600. Starting TEST_A_MAX.\r\n");
			}
			} else if (state == STATE_TEST_A_MAX) {
			if (servo_a_step_toward(PROBE_MAX_US, PROBE_STEP_US)) {
				a_max_us = servo_a_get_us();
				servo_a_stop();
				motor_a_active = 0U;
				servo_b_set_us(PROBE_START_US);
				motor_b_active = 1U;
				state = STATE_TEST_B_MIN;
				UART_puts("Hit 2200us ceiling without press; A_MAX_US=2200. Starting TEST_B_MIN.\r\n");
			}
			} else if (state == STATE_TEST_B_MIN) {
			if (servo_b_step_toward(PROBE_MIN_US, PROBE_STEP_US)) {
				b_min_us = servo_b_get_us();
				servo_b_stop();
				motor_b_active = 0U;
				servo_b_set_us(PROBE_START_US);
				motor_b_active = 1U;
				state = STATE_TEST_B_MAX;
				UART_puts("Hit 600us floor without press; B_MIN_US=600. Starting TEST_B_MAX.\r\n");
			}
			} else if (state == STATE_TEST_B_MAX) {
			if (servo_b_step_toward(PROBE_MAX_US, PROBE_STEP_US)) {
				b_max_us = servo_b_get_us();
				servo_b_stop();
				motor_b_active = 0U;
				state = STATE_RESET;
				UART_puts("Hit 2200us ceiling without press; B_MAX_US=2200.\r\n");
			}
			} else if (state == STATE_RESET) {
			servo_a_stop();
			servo_b_stop();
			motor_a_active = 0U;
			motor_b_active = 0U;
			led0_set(0U);

			send_calibration_report(a_min_us, a_max_us, b_min_us, b_max_us);
			_delay_ms(50);

			wdt_enable(WDTO_15MS);
			while (1) {
				/* Wait for Watchdog reset */
			}
		}

		led0_set((motor_a_active || motor_b_active) ? 1U : 0U);

		log_ms += 20U;
		if (log_ms >= 2000U) {
			log_ms = 0U;
			if (state == STATE_TEST_A_MIN || state == STATE_TEST_A_MAX) {
				UART_puts("A_us=");
				UART_put_int32((int32_t)servo_a_get_us());
				UART_puts("\r\n");
				} else if (state == STATE_TEST_B_MIN || state == STATE_TEST_B_MAX) {
				UART_puts("B_us=");
				UART_put_int32((int32_t)servo_b_get_us());
				UART_puts("\r\n");
			}
		}

		_delay_ms(20);
	}
}
