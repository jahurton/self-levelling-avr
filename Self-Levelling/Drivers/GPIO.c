/*
 * GPIO.c
 *
 * Created: 05/12/2026 19:18:50
 *  Author: JAHurton
 */ 

#include "GPIO.h"
#include <avr/io.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

// SERVOS

/* Convert microseconds to Timer1 ticks at 2 MHz (prescaler = 8 -> 0.5 us/tick) */
static uint16_t us_to_ticks(uint16_t pulse_us) {
    if (pulse_us < SERVO_MIN_US) {
        pulse_us = SERVO_MIN_US;
    } else if (pulse_us > SERVO_MAX_US) {
        pulse_us = SERVO_MAX_US;
    }

    /* 1 us = 2 ticks when F_CPU = 16 MHz and prescaler = 8 */
    return (uint16_t)(pulse_us * 2U);
}

void servo_pwm_init(void) {
    /* Configure PB1 (OC1A) and PB2 (OC1B) as outputs */
    DDRB |= (1 << PB1) | (1 << PB2);

    /* Mode 14: Fast PWM with TOP = ICR1
     * WGM13:0 = 1110 -> WGM13=1, WGM12=1, WGM11=1, WGM10=0
     * COM1A1=1, COM1A0=0 -> non-inverting PWM on OC1A (PB1)
     * COM1B1=1, COM1B0=0 -> non-inverting PWM on OC1B (PB2)
     */
    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); /* Prescaler = 8 -> 2 MHz tick */

    /* 20 ms period (50 Hz) at 2 MHz tick: 20000 us * 2 ticks/us - 1 = 39999 */
    ICR1 = 39999U;

    /* Start both channels at neutral center (1500 us = 3000 ticks) */
    OCR1A = us_to_ticks(SERVO_MID_US);
    OCR1B = us_to_ticks(SERVO_MID_US);
}

void servo_pi_set_us(uint16_t pulse_us) {
    /* Ensure OC1A non-inverting output is connected in case it was stopped */
    TCCR1A |= (1 << COM1A1);
    OCR1A = us_to_ticks(pulse_us);
}

void servo_ro_set_us(uint16_t pulse_us) {
    TCCR1A |= (1 << COM1B1);
    OCR1B = us_to_ticks(pulse_us);
}

void servo_pi_stop(void) {
    /* Disconnect OC1A from pin PB1 and drive PB1 low (no 50 Hz control pulses) */
    TCCR1A &= ~(1 << COM1A1);
    PORTB &= ~(1 << PB1);
}

void servo_ro_stop(void) {
	TCCR1A &= ~(1 << COM1B1);
	PORTB &= ~(1 << PB2);
}

// LEDS

void led0_init(void) {
	/* Set PB5 as output so it can drive LED0 */
	DDRB |= (1 << PB5);

	/* Start with PB5 high */
	PORTB |= (1 << PB5);
}

void led0_toggle(void) {
	PINB = (1 << PB5);
}