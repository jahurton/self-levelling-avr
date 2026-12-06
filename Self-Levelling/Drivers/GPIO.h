/*
GPIO.h
 *
 * Created: 05/12/2026 19:17:42
 *  Author: JAHurton
 */ 


#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

// SERVOS

/* Safe pulse-width bounds in microseconds (TODO: Test) */
#define SERVO_MIN_US 1200U
#define SERVO_MID_US 1500U
#define SERVO_MAX_US 1800U

/* Initialize Timer1 for 50 Hz PWM on OC1A (PB1) and OC1B (PB2) */
void servo_pwm_init(void);

/* Set pulse width in microseconds (PB1, Pitch servo) */
void servo_pi_set_us(uint16_t pulse_us);

/* Set pulse width in microseconds (PB2, Roll servo) */
void servo_ro_set_us(uint16_t pulse_us);

/* Stop PWM output */
void servo_pi_stop(void);
void servo_ro_stop(void);

// LEDS

/* Configure PB5 (LED0) as a digital output */
void led0_init(void);

/* Toggle the state of PB5 (LED0) */
void led0_toggle(void);

#endif /* GPIO_H */