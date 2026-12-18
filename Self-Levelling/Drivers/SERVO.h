/*
 * SERVO.h  -  servo driver (Timer1 hardware PWM, 50 Hz).
 *
 */

#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

// These limits experimentally determined: min/max extension without linkages 
// becoming collinear with servo horns
#define SERVO_MIN_US  700U
#define SERVO_MID_US  1500U
#define SERVO_MAX_US  2200U

typedef enum {
    SERVO_A = 0,
    SERVO_B = 1
} servo_ch_t;

// Servo A tilts the platform about X (roll), servo B about Y (pitch). */
#define SERVO_ROLL   SERVO_A
#define SERVO_PITCH  SERVO_B

// Initialisation
void servo_pwm_init(void);

// Returns most recent commanded pulse width
uint16_t servo_get_us(servo_ch_t ch);

// Limits a pulse width to SERVO_MIN_US..SERVO_MAX_US
uint16_t servo_clamp_us(uint16_t pulse_us);

// Slew-rate-limited move
uint8_t servo_step_toward(servo_ch_t ch, uint16_t target_us, uint16_t max_step_us);

// Stops the pulses to one / both servos 
void servo_stop(servo_ch_t ch);
void servo_stop_all(void);

#endif /* SERVO_H */
