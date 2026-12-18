/*
 * CONTROL.h  -  PID controller, hysteresis ("hold") and stall detection.
 */

#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>

/* Default PID gains. KP is us of servo pulse per degree of error,
 * KI is us per (degree x second), KD is us per (degree per second) */
#define DEFAULT_KP_US_PER_DEG    24.0f
#define DEFAULT_KI_US_PER_DEG_S  170.0f
#define DEFAULT_KD_US_PER_DPS    0.7f
// integral cannot increase beyond this, helps avoid windup/overcorrection
#define DEFAULT_INT_LIMIT_US     700.0f		

// Hysteresis: Two different thresholds stop twitching when error is near one threshold
#define HOLD_ENTER_DEG           0.6f
#define HOLD_EXIT_DEG            0.7f

// Stall window looks for movement commanded with no response
#define STALL_WINDOW_TICKS       20U
#define STALL_MIN_ERR_DEG        5.0f
#define STALL_MIN_TILT_DEG       0.2f
#define STALL_TRIPS_REQUIRED     3U

// These parameters allow tuning the PID settings from dashboard
typedef struct {
    float    kp_us_per_deg;
    float    ki_us_per_deg_s;
    float    kd_us_per_dps;
    float    integral_limit_us;
    uint16_t op_mode;			// previously used in debugging
    uint16_t manual_roll_us;	// manual servo positions (servo A)
    uint16_t manual_pitch_us;	// (servo B)
} ctrl_params_t;

// Polarity and the servo pulse-width range for each servo
typedef struct {
    float    sign;        // + or - depending on servo mounting position
    uint16_t mid_us;      // servo centre
    uint16_t min_us;      // lowest allowed pulse
    uint16_t max_us;      // highest allowed pulse
} axis_cfg_t;

// State of the stall detector
typedef struct {
    uint8_t window_ticks;
    uint8_t strikes;
    float   start_roll_deg;
    float   start_pitch_deg;
} stall_detector_t;

// Initialises parameters p with the default gains and centred manual positions
void ctrl_params_init(ctrl_params_t *p);

// Hysteresis function. Returns 1 (in band, servo idle) or 0
uint8_t update_hold(uint8_t hold, float err_deg);

// PID controller for one axis, returns the servo pulse width (us) to aim for
uint16_t axis_ctrl(const ctrl_params_t *p, const axis_cfg_t *cfg, float *integ,
                   float err_deg, float rate_dps, float dt_s);

// Restarts the stall detector from current angles
void stall_reset(stall_detector_t *s, float roll_deg, float pitch_deg);

// Called once per tick while the controller is active. Returns 1 on confirmed stall
uint8_t stall_update(stall_detector_t *s, float roll_deg, float pitch_deg,
                     float err_roll_deg, float err_pitch_deg);

#endif /* CONTROL_H */
