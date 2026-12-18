/*
 * CONTROL.c  -  PID controller, hysteresis ("hold") and stall detection.
 */

#include "CONTROL.h"
#include "SERVO.h"

#include <math.h>

// Helper: limits a float to the range min_v..max_v.
static float clamp_f(float val, float min_v, float max_v) {
    if (val < min_v) return min_v;
    if (val > max_v) return max_v;
    return val;
}

void ctrl_params_init(ctrl_params_t *p) {
    p->kp_us_per_deg     = DEFAULT_KP_US_PER_DEG;
    p->ki_us_per_deg_s   = DEFAULT_KI_US_PER_DEG_S;
    p->kd_us_per_dps     = DEFAULT_KD_US_PER_DPS;
    p->integral_limit_us = DEFAULT_INT_LIMIT_US;
    p->op_mode           = 0U;
    p->manual_roll_us    = SERVO_MID_US;
    p->manual_pitch_us   = SERVO_MID_US;
}

/* Hysteresis function). Once holding, the axis stays in hold until the error 
 * exceeds HOLD_EXIT_DEG (0.7 deg), it only enters hold below HOLD_ENTER_DEG (0.6 deg). */
uint8_t update_hold(uint8_t hold, float err_deg) {
    float a = fabsf(err_deg);
    if (hold) {
        return (a < HOLD_EXIT_DEG) ? 1U : 0U;
    }
    return (a < HOLD_ENTER_DEG) ? 1U : 0U;
}

/* PID controller for one axis, returns the servo pulse width (us) to aim for
 * err_deg = tilt error, rate_dps = gyro rate, cfg = polarity and servo range, dt_s = time step
 * P and D: pd = sign x (kp x error + kd x rate). The D term uses the
 *   measured rotation rate from the gyro instead of differentiating the
 *   error, which avoids amplifying noise.
 * - I: di = sign x ki x error x dt is added to the running integral, which is
 *   capped to +-integral_limit.
 * - Output = servo centre + P/D + I, limited to the servo range. */
uint16_t axis_ctrl(const ctrl_params_t *p, const axis_cfg_t *cfg, float *integ,
                   float err_deg, float rate_dps, float dt_s) {
    float pd = cfg->sign * (p->kp_us_per_deg * err_deg + p->kd_us_per_dps * rate_dps);
    float di = cfg->sign * p->ki_us_per_deg_s * err_deg * dt_s;
    float i_new = clamp_f(*integ + di, -p->integral_limit_us, p->integral_limit_us);
    float cmd_us = (float)cfg->mid_us + pd + i_new;

    // Anti-windup prevents Integral from growing while servo is maxed out
    if ((cmd_us > (float)cfg->max_us && di > 0.0f) ||
        (cmd_us < (float)cfg->min_us && di < 0.0f)) {
        i_new = *integ;
        cmd_us = (float)cfg->mid_us + pd + i_new;
    }

    *integ = i_new;

    // Limit to the servo range, then round to the nearest us
    return (uint16_t)(clamp_f(cmd_us, (float)cfg->min_us, (float)cfg->max_us) + 0.5f);
}

void stall_reset(stall_detector_t *s, float roll_deg, float pitch_deg) {
    s->window_ticks    = 0U;
    s->strikes         = 0U;
    s->start_roll_deg  = roll_deg;
    s->start_pitch_deg = pitch_deg;
}

/* Every STALL_WINDOW_TICKS (20 ticks = 200 ms) compare the angle with the angle at the 
 * start of the window. If the error is large but the movement tiny, servo may be stalling */
uint8_t stall_update(stall_detector_t *s, float roll_deg, float pitch_deg,
                     float err_roll_deg, float err_pitch_deg) {
    uint8_t confirmed = 0U;

    if (s->window_ticks == 0U) {
        s->start_roll_deg  = roll_deg;
        s->start_pitch_deg = pitch_deg;
    }

    s->window_ticks++;
    if (s->window_ticks >= STALL_WINDOW_TICKS) {
        float dx = fabsf(roll_deg  - s->start_roll_deg);
        float dy = fabsf(pitch_deg - s->start_pitch_deg);
        uint8_t large_err = (fabsf(err_roll_deg)  > STALL_MIN_ERR_DEG) ||
                            (fabsf(err_pitch_deg) > STALL_MIN_ERR_DEG);

        if (large_err && (dx < STALL_MIN_TILT_DEG) && (dy < STALL_MIN_TILT_DEG)) {
            s->strikes++;
			// confirm stall after STALL_TRIPS_REQUIRED failures
            if (s->strikes >= STALL_TRIPS_REQUIRED) {
                confirmed = 1U;
            }
        } else if (s->strikes > 0U) {
			// strike count improves if window passes without fault condition
            s->strikes--;
        }
        s->window_ticks = 0U;
    }
    return confirmed;
}
