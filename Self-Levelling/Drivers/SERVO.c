/*
 * SERVO.c
 *
 * Created: 06/12/2026 20:49:28
 *  Author: JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include "GPIO.h"
#include <avr/io.h>
#include <util/delay.h>

/* Track current commanded pulse widths in microseconds */
static uint16_t current_a_us = SERVO_MID_US;
static uint16_t current_b_us = SERVO_MID_US;

/* Clamp requested pulse width to safe mechanical limits */
static uint16_t clamp_us(uint16_t pulse_us) {
	if (pulse_us < SERVO_MIN_US) {
		return SERVO_MIN_US;
	}
	if (pulse_us > SERVO_MAX_US) {
		return SERVO_MAX_US;
	}
	return pulse_us;
}

/* Convert microseconds to Timer1 ticks at 2 MHz (prescaler = 8 -> 0.5 us/tick) */
static uint16_t us_to_ticks(uint16_t pulse_us) {
	return (uint16_t)(clamp_us(pulse_us) * 2U);
}

/* Move 'current' toward 'target' by at most 'max_step' without underflow/overflow */
static uint16_t step_value(uint16_t current, uint16_t target, uint16_t max_step) {
	if (max_step == 0U) {
		return current;
	}

	if (current < target) {
		uint16_t diff = target - current;
		return (diff <= max_step) ? target : (uint16_t)(current + max_step);
		} else if (current > target) {
		uint16_t diff = current - target;
		return (diff <= max_step) ? target : (uint16_t)(current - max_step);
	}

	return current;
}

void servo_pwm_init(void) {
	/* Configure PB1 (OC1A) and PB2 (OC1B) as outputs */
	DDRB |= (1 << PB1) | (1 << PB2);

	/* Mode 14: Fast PWM with TOP = ICR1; non-inverting output on OC1A and OC1B */
	TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); /* Prescaler = 8 -> 2 MHz */

	/* 20 ms period (50 Hz) at 2 MHz timer clock */
	ICR1 = 39999U;

	/* Initialize both channels at neutral center */

	current_a_us = clamp_us(SERVO_MID_US);
	OCR1A = us_to_ticks(current_a_us);
	_delay_ms(200);
	servo_a_stop();
	
	current_b_us = clamp_us(SERVO_MID_US);
	OCR1B = us_to_ticks(current_b_us);
	_delay_ms(200);
	servo_b_stop();
}

void servo_a_set_us(uint16_t pulse_us) {
	current_a_us = clamp_us(pulse_us);
	TCCR1A |= (1 << COM1A1);
	OCR1A = us_to_ticks(current_a_us);
}

void servo_b_set_us(uint16_t pulse_us) {
	current_b_us = clamp_us(pulse_us);
	TCCR1A |= (1 << COM1B1);
	OCR1B = us_to_ticks(current_b_us);
}

uint16_t servo_a_get_us(void) {
	return current_a_us;
}

uint16_t servo_b_get_us(void) {
	return current_b_us;
}

uint8_t servo_a_step_toward(uint16_t target_us, uint16_t max_step_us) {
	uint16_t clamped_target = clamp_us(target_us);
	current_a_us = step_value(current_a_us, clamped_target, max_step_us);
	TCCR1A |= (1 << COM1A1);
	OCR1A = us_to_ticks(current_a_us);
	return (current_a_us == clamped_target) ? 1 : 0;
}

uint8_t servo_b_step_toward(uint16_t target_us, uint16_t max_step_us) {
	uint16_t clamped_target = clamp_us(target_us);
	current_b_us = step_value(current_b_us, clamped_target, max_step_us);
	TCCR1A |= (1 << COM1B1);
	OCR1B = us_to_ticks(current_b_us);
	return (current_b_us == clamped_target) ? 1 : 0;
}

void servo_a_stop(void) {
	TCCR1A &= ~(1 << COM1A1);
	PORTB &= ~(1 << PB1);
}

void servo_b_stop(void) {
	TCCR1A &= ~(1 << COM1B1);
	PORTB &= ~(1 << PB2);
}
