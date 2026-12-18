/*
 * TICK.c  -  10 ms control tick from Timer2.
 */

#include "TICK.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>

// Flag set by the Timer2 interrupt every 10 ms and cleared by tick_wait()
static volatile uint8_t tick_flag = 0U;

// ISR only sets flag that tick is due, all work done in main
ISR(TIMER2_COMPA_vect) {
    tick_flag = 1U;
}

/* Sets up Timer2 to generate the 10 ms control tick:
 * - WGM21 selects CTC mode (Clear Timer on Compare match): the counter counts
 *   up to OCR2A, then restarts at 0.
 * - CS22|CS21|CS20 selects the clk/1024 prescaler: 16 MHz / 1024 = 15625
 *   counts per second.
 * - OCR2A = 155 means 156 counts per period (0..155), so 156 / 15625 =
 *   9.984 ms = 100.16 Hz.
 * - OCIE2A enables the compare-match interrupt, which runs
 *   ISR(TIMER2_COMPA_vect). */
void tick_init(void) {
    TCCR2A = (1 << WGM21);                              // CTC mode
    TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);   // clk/1024 = 15625 Hz
    OCR2A  = TICK_OCR2A_VALUE;                          // 156 counts -> 100.16 Hz
    TIMSK2 = (1 << OCIE2A);
}

// CPU enters idle sleep until tick interrupt wakes it
void tick_wait(void) {
    set_sleep_mode(SLEEP_MODE_IDLE);
    cli();
    while (!tick_flag) {
        sleep_enable();
        sei();
        sleep_cpu();
        sleep_disable();
        cli();
    }
    tick_flag = 0U;
    sei();
}

void tick_force(void) {
    tick_flag = 1U;
}
