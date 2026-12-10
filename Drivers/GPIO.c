/*
 * GPIO.c
 *
 * Created: 05/12/2026 19:18:50
 *  Author: JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include "GPIO.h"
#include <avr/io.h>

// LEDS

void led0_init(void) {
	/* Set PB5 as output: LED0 */
	DDRB |= (1 << PB5);

	/* Start with PB5 high */
	PORTB |= (1 << PB5);
}

void led0_toggle(void) {
	PINB = (1 << PB5);
}

// SWITCHES

volatile uint8_t sw0_press_pending = 0U;

void sw0_init(void) {
	/* Configure PB7 as input with internal pull-up (SW0 is active-low) */
	DDRB &= ~(1 << PB7);
	PORTB |= (1 << PB7);

	/* Enable Pin Change Interrupt 0 (covers PCINT7..0, including PB7) */
	PCICR |= (1 << PCIE0);
	PCMSK0 |= (1 << PCINT7);
}



