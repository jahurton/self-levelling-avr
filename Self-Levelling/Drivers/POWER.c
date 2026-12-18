/*
 * POWER.c  -  low-power "polling sleep" and unused-peripheral shut-down.
 */

#include "config.h"
#include "POWER.h"
#include "GPIO.h"
#include "MPU6050.h"
#include "SERVO.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <avr/power.h>
#include <avr/wdt.h>
#include <math.h>

// Sleep wake-up thresholds
#define WAKE_TILT_THRESH_DEG     1.5f
#define WAKE_GYRO_THRESH_RAW     400.0f

// Triggers I2C recovery on failed reads
#define SLEEP_I2C_FAIL_LIMIT     3U

// Empty interrupt wakes from sleep mode when WD timer expires and continues
EMPTY_INTERRUPT(WDT_vect)

// Empty interrupt wakes from sleep when SW0 interrupt fires and continues
EMPTY_INTERRUPT(PCINT0_vect)

/*  Watchdog timer wakes from low-power sleep every ~125ms
 *   cli() and the saved SREG: interrupts are off during enable sequence
 *   and the previous interrupt state is restored afterwards.
 *   wdt_reset(): restart the watchdog counter.
 *   MCUSR &= ~(1 << WDRF): clear the "watchdog reset event" flag
 * - WDTCSR = WDCE | WDE: allows changing WD settings
 * - WDTCSR = WDIE | WDP1 | WDP0: enable WD INTERRUPT (WDIE, with WDE = 0 so no reset) 
 *   and select 125 ms timeout (WDP3:0 = 0011). */
static void wdt_enable_125ms_irq(void) {
    uint8_t sreg = SREG;
    cli();
    wdt_reset();
    MCUSR &= ~(1 << WDRF);
    WDTCSR = (1 << WDCE) | (1 << WDE);
    WDTCSR = (1 << WDIE) | (1 << WDP1) | (1 << WDP0);
    SREG = sreg;
}

// Watchdog is switched off again
static void wdt_disable_irq(void) {
    uint8_t sreg = SREG;
    cli();
    wdt_reset();
    MCUSR &= ~(1 << WDRF);
    wdt_disable();
    SREG = sreg;
}

/* CPU enters power-down sleep mode. Every 125 ms the watchdog lets the CPU poll
 * MPU-6050 and check for movement or a button press; if none, it sleeps again. 
 * *out_roll_deg / *out_pitch_deg are angles when wake-up was caused by movement */
void power_polling_sleep(const wake_ref_t *ref, float *out_roll_deg, float *out_pitch_deg) {
    mpu6050_raw_t sample;
    uint8_t fail_streak = 0U;

    // No servo pulses while asleep
    servo_stop_all();

    // Enable button-press wake-up interrupt
    PCMSK0 |= (1 << SW0_PCINT);
    PCIFR   = (1 << PCIF0);
    PCICR  |= (1 << PCIE0);

    // Start 125 ms wake-up timer
    wdt_enable_125ms_irq();

    set_sleep_mode(SLEEP_MODE_PWR_DOWN);

    // Sleep loop: sleep, wake, check the wake-up reasons, go back to sleep
    while (1) {
        // Interrupts disabled for enabling sleep mode to prevent race conditions
        cli();
        sleep_enable();
        sei();

        sleep_cpu();
		// Loop pauses here until interrupt (WDT or press) resumes
        sleep_disable();

        /* 1. Check if SW0 was pressed: leave the sleep loop. */
        if (sw0_press()) {
            break;
        }


        /* 2. Poll the MPU-6050 for a tilt change or a rotational bump. */
        if (mpu6050_read_raw(&sample)) {
            fail_streak = 0U;

            float acc_roll = 0.0f, acc_pitch = 0.0f;
            mpu6050_accel_angles_deg(&sample, &acc_roll, &acc_pitch);

            // net gyro rates = reading minus bias, as positive magnitudes
            float gx_net = fabsf((float)sample.gx - ref->gx_bias);
            float gy_net = fabsf((float)sample.gy - ref->gy_bias);

            // Wake up if thresholds exceeded
            if ((fabsf(acc_roll  - ref->roll_deg)  > WAKE_TILT_THRESH_DEG) ||
                (fabsf(acc_pitch - ref->pitch_deg) > WAKE_TILT_THRESH_DEG) ||
                (gx_net > WAKE_GYRO_THRESH_RAW) ||
                (gy_net > WAKE_GYRO_THRESH_RAW)) {
                *out_roll_deg  = acc_roll;
                *out_pitch_deg = acc_pitch;
                break;
            }
        } else {
            // I2C recovery
            fail_streak++;
            if (fail_streak >= SLEEP_I2C_FAIL_LIMIT) {
                mpu6050_recover();
                fail_streak = 0U;
            }
        }
    }

    // Leaving sleep: desiable timer and pin-change interrupt
    wdt_disable_irq();
    PCICR &= ~(1 << PCIE0);
}

