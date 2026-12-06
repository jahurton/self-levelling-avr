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
	/* Start serial link at 57600 baud */
	uart0_init(57600);


	led0_init();
	servo_pwm_init();

	/* Test normal values plus out-of-range values to verify clamping */
	const uint16_t test_us[] = { 1500U, 1100U, 1900U, 500U, 2600U };
	const uint8_t count = 5;
	uint8_t idx = 0;
	uint8_t piro_tog = 0;
	
	servo_pi_stop();
	servo_ro_stop();

	uart0_puts("PWM register & clamp check (no servo)\r\n");

	while (1) {
		uint16_t req = test_us[idx];
		if (piro_tog) servo_pi_set_us(req);
		else servo_ro_set_us(req);
		
		/* Read back OCR1A to verify the actual hardware register value */
		uart0_puts("req_us=");
		uart0_put_int32(req);
		uart0_puts(" OCR1A=");
		uart0_put_int32(OCR1A);
		uart0_puts(" (~us=");
		uart0_put_int32((uint16_t)(OCR1A / 2U));
		uart0_puts(")\r\n");

		led0_toggle();
		_delay_ms(1000);

		idx++;
		if (idx >= count) {
			idx = 0;
			servo_pi_stop();
			servo_ro_stop();
			piro_tog ^= 1;
				
		}
	}
}