/*
 * POWER.h  -  low-power polling sleep
 */

#ifndef POWER_H
#define POWER_H

#include <stdint.h>

// Initial conditions, used to decide when to wake
typedef struct {
    float roll_deg;     
    float pitch_deg;    
    float gx_bias;  
    float gy_bias;
} wake_ref_t;

// Power down sleep with ~125ms polling
void power_polling_sleep(const wake_ref_t *ref, float *out_roll_deg, float *out_pitch_deg);

#endif /* POWER_H */
