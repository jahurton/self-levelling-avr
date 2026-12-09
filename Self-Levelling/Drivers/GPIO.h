/*
GPIO.h
 *
 * Created: 05/12/2026 19:17:42
 *  Author: JAHurton
 */ 


#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

// I2C  -----------------

void i2c0_init_100k(void);
uint8_t i2c0_read_reg(uint8_t dev_addr_7bit, uint8_t reg_addr, uint8_t *data);
uint8_t i2c0_write_reg(uint8_t dev_addr_7bit, uint8_t reg_addr, uint8_t data);
/* Burst read */
uint8_t i2c0_read_bytes(uint8_t dev_addr_7bit, uint8_t start_reg, uint8_t *buf, uint8_t len);

// SERVOS  ----------------

/* Safe pulse-width bounds in microseconds (adjusted after checking mechanical limits) */
#define SERVO_MIN_US 650U
#define SERVO_MID_US 1500U
#define SERVO_MAX_US 2200U

/* Initialize Timer1 for 50 Hz PWM on OC1A (PB1) and OC1B (PB2) */
void servo_pwm_init(void);

/* Set pulse width immediately (clamped to SERVO_MIN_US..SERVO_MAX_US) */
void servo_a_set_us(uint16_t pulse_us);
void servo_b_set_us(uint16_t pulse_us);

/* Read back current commanded pulse width in microseconds */
uint16_t servo_a_get_us(void);
uint16_t servo_b_get_us(void);

/* Step Channel A toward target_us by at most max_step_us; returns true when reached */
uint8_t servo_a_step_toward(uint16_t target_us, uint16_t max_step_us);

/* Step Channel B toward target_us by at most max_step_us; returns true when reached */
uint8_t servo_b_step_toward(uint16_t target_us, uint16_t max_step_us);

/* Disconnect PWM output on a channel so the servo stops receiving pulses */
void servo_a_stop(void);
void servo_b_stop(void);

// Servo test (no longer needed?)
int ServoTest(void);

// LEDS  ------------------

/* Configure PB5 (LED0) as a digital output */
void led0_init(void);

/* Toggle the state of PB5 (LED0) */
void led0_toggle(void);

// SWITCHES  --------------------

void sw0_init(void);
volatile uint8_t sw0_press_pending;

#endif /* GPIO_H */