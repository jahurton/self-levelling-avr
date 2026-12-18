/*
 * SERVO.c  -  servo driver (Timer1 hardware PWM, 50 Hz).
 */

#include "config.h"
#include "SERVO.h"

#include <avr/io.h>
#include <util/delay.h>

// Timer1 runs at F_CPU / 8 = 2 MHz, so one tick is 0.5 us and 20 ms period is 40000 ticks
#define SERVO_TIMER_PRESCALER  8UL
#define SERVO_PERIOD_HZ        50UL		// from servo datasheet
#define SERVO_TOP_TICKS        ((F_CPU / SERVO_TIMER_PRESCALER / SERVO_PERIOD_HZ) - 1UL)

// Most recent commanded pulse width for each servo
static uint16_t current_us[2] = { SERVO_MID_US, SERVO_MID_US };

// Clamp to safe values
uint16_t servo_clamp_us(uint16_t pulse_us) {
    if (pulse_us < SERVO_MIN_US) {
        return SERVO_MIN_US;
    }
    if (pulse_us > SERVO_MAX_US) {
        return SERVO_MAX_US;
    }
    return pulse_us;
}

// Convert us to Timer1 ticks
static uint16_t us_to_ticks(uint16_t pulse_us) {
    return (uint16_t)(pulse_us * 2U);
}

// Slew limiting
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

/* Writes target pulse width of one channel to PWM pin register. 
 * Setting COM1x1 again reconnects the pin if servo_stop() disconnected it */
static void write_compare(servo_ch_t ch, uint16_t pulse_us) {
    if (ch == SERVO_A) {
        TCCR1A |= (1 << COM1A1);
        OCR1A = us_to_ticks(pulse_us);
    } else {
        TCCR1A |= (1 << COM1B1);
        OCR1B = us_to_ticks(pulse_us);
    }
}

/* Timer1 generates 2 50Hz PWM signals
 * - DDRB bits PB1 / PB2 = outputs; these pins are OC1A / OC1B, the Timer1
 *   compare outputs.
 * - ICR1 = 39999: the counter runs 0..39999 = 40000 ticks x 0.5 us = 20 ms
 *   = 50 Hz. It is written first, before the timer is started.
 * - OCR1A / OCR1B are loaded with the centre position before the outputs are
 *   enabled, so no unwanted glitch pulse can appear.
 * - COM1A1 / COM1B1: non-inverting PWM: the pin goes high at the start of
 *   each 20 ms period and low when the counter reaches OCR1x.
 * - WGM13:0 = 1110 (WGM11 in TCCR1A; WGM13 and WGM12 in TCCR1B) = Fast PWM
 *   mode 14, where the counter counts up to the value in ICR1 (TOP) and
 *   restarts.
 * - CS11: clock prescaler 8, so the timer ticks at 2 MHz (0.5 us). Setting
 *   this bit starts the timer.
 * - Pulse width in microseconds = OCR1x / 2.
 * servo_pwm_init() leaves both servos stopped at a central position */
void servo_pwm_init(void) {
    DDRB |= (1 << PB1) | (1 << PB2);

    ICR1  = (uint16_t)SERVO_TOP_TICKS;

    current_us[SERVO_A] = SERVO_MID_US;
    current_us[SERVO_B] = SERVO_MID_US;
    OCR1A = us_to_ticks(SERVO_MID_US);
    OCR1B = us_to_ticks(SERVO_MID_US);

    TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);

    _delay_ms(200);   // blocking, but this is a one-off initialisation
    servo_stop_all();
}

// Returns most recent commanded pulse width in us
uint16_t servo_get_us(servo_ch_t ch) {
    return current_us[ch];
}

/* Moves servo at most max_step_us towards target_us, re-connects PWM output,
 * writes the new compare value. Returns 1 if the target has been reached */
uint8_t servo_step_toward(servo_ch_t ch, uint16_t target_us, uint16_t max_step_us) {
    uint16_t clamped_target = servo_clamp_us(target_us);
    current_us[ch] = step_value(current_us[ch], clamped_target, max_step_us);
    write_compare(ch, current_us[ch]);
    return (current_us[ch] == clamped_target) ? 1U : 0U;
}

/* Switches one servo signal off: COM1x1 = 0 disconnects OC1x from the PWM hardware, 
 * and the pin is then forced low */
void servo_stop(servo_ch_t ch) {
    if (ch == SERVO_A) {
        TCCR1A &= ~(1 << COM1A1);
        PORTB  &= ~(1 << PB1);
    } else {
        TCCR1A &= ~(1 << COM1B1);
        PORTB  &= ~(1 << PB2);
    }
}

void servo_stop_all(void) {
    servo_stop(SERVO_A);
    servo_stop(SERVO_B);
}
