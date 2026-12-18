/*
 * TICK.h  -  10 ms control tick from Timer2.
 *
 * main loop must run at a fixed rate so that the filters and
 * the PID controller can use a constant time step dt. Timer2 raises an
 * interrupt every 9.984 ms (about 100.16 Hz); the interrupt only sets a
 * flag, and the main loop waits for that flag with tick_wait()
 */

#ifndef TICK_H
#define TICK_H

#include "config.h"
#include <stdint.h>

/* Timer2 counts at F_CPU / 1024 = 15625 Hz and restarts after
 * OCR2A + 1 = 156 counts, so a tick lasts 156 x 1024 / 16 MHz = 9.984 ms. */
#define TICK_OCR2A_VALUE   155U
#define TICK_PRESCALER     1024.0f
#define TICK_DT_S          (((float)(TICK_OCR2A_VALUE + 1U) * TICK_PRESCALER) / (float)F_CPU)

// Starts Timer2 and its interrupt
void tick_init(void);

// Sleeps (idle mode) until the next tick, then clears the tick flag
void tick_wait(void);

// Forces immediate tick after waking from power-down sleep
void tick_force(void);

#endif /* TICK_H */
