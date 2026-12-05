/*
 * GPIO.c
 *
 * Created: 05/12/2026 19:18:50
 *  Author: JAHurton
 */ 

#include "GPIO.h"
#include <avr/io.h>

void led0_init(void) {
	/* Set PB5 as output so it can drive LED0 */
	DDRB |= (1 << PB5);

	/* Start with PB5 high */
	PORTB |= (1 << PB5);
}

void led0_toggle(void) {
	PINB = (1 << PB5);
}