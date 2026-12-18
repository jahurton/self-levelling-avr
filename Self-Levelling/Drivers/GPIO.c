/*
 * GPIO.c  -  LED0 and push-button SW0.
 */

#include "GPIO.h"
#include <avr/io.h>

/* ---------------------------------------------------------------- LEDs */

// LED0
void led0_init(void) {
    // Set the LED pin as output
    DDRB |= (1 << LED0_PIN);

    // Start with pin high: LED is lit until after start-up
    PORTB |= (1 << LED0_PIN);
}

void led0_toggle(void) {
    PINB = (1 << LED0_PIN);
}

void led0_on(void) {
    PORTB |= (1 << LED0_PIN);
}

void led0_off(void) {
    PORTB &= ~(1 << LED0_PIN);
}

/* ------------------------------------------------------------ Switches */

// SW0 active-low input
void sw0_init(void) {
    DDRB  &= ~(1 << SW0_PIN);
    PORTB |=  (1 << SW0_PIN);
}

uint8_t sw0_press(void) {
    return ((PINB & (1 << SW0_PIN)) == 0U) ? 1U : 0U;
}

// Debouncing: looks for 3 consecutive reads (over 30ms) of same state
uint8_t sw0_pressed_event(void) {
    // Stable state records current "accepted" state
    static uint8_t stable_state = 1U;
	// Counts consecutive readings of new state
    static uint8_t bounce_cnt = 0U;

    uint8_t raw = sw0_press() ? 0U : 1U;

    if (raw == stable_state) {
        bounce_cnt = 0U;
        return 0U;
    }

    bounce_cnt++;
    if (bounce_cnt >= 3U) {				// ~30 ms debounce at 100 Hz
        stable_state = raw;
        bounce_cnt = 0U;
        // Only a change to 0 (button going down) is reported as a press
        if (stable_state == 0U) {
            return 1U;
        }
    }
    return 0U;
}
