/*
 * GPIO.h  -  LED0 and push-button SW0.
 */

#ifndef GPIO_H
#define GPIO_H

#include <stdint.h>

#define LED0_PIN   PB5
#define SW0_PIN    PB7
#define SW0_PCINT  PCINT7

// LEDs

/* Configures PB5 (LED0) as an output and switches it on. */
void led0_init(void);
void led0_on(void);
void led0_off(void);
void led0_toggle(void);

// Switches

void sw0_init(void);
uint8_t sw0_press(void);			// returns 1 if SW0 reads 0, no debouncing
uint8_t sw0_pressed_event(void);	// returns 1 on "accepted" debounced press detected

#endif /* GPIO_H */
