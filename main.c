/*
 * Self-Levelling.c
 *
 * Created: 01/12/2026 15:59:49
 * Author : JAHurton
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdint.h>
#include <math.h>
#include "drivers/GPIO.h"
#include "drivers/UART0.h"

#define MPU6050_ADDR             0x68U
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU

/* Default +-2g (16384 LSB/g) and +-250 dps (131 LSB/(deg/s)) */
#define ACCEL_LSB_PER_G          16384.0f
#define GYRO_LSB_PER_DPS         131.0f
#define RAD_TO_DEG               57.2957795f

/* Timer2 ~100.16 Hz tick: (155 + 1) * 1024 / 16 MHz */
#define TICK_DT_S                0.009984f
#define COMP_ALPHA               0.99f
#define CAL_SAMPLES              50U

/* Calibrated safe per-servo bounds (buffered away from collinear lockup) */
#define SERVO_A_MIN_SAFE_US      950U
#define SERVO_A_MID_SAFE_US      1475U
#define SERVO_A_MAX_SAFE_US      2200U

#define SERVO_B_MIN_SAFE_US      900U
#define SERVO_B_MID_SAFE_US      1600U
#define SERVO_B_MAX_SAFE_US      2200U

/* Feedback polarity from your sweep plot:
 * +ServoA -> +X tilt, so -X tilt corrects +X error (-1.0f)
 * +ServoB -> -Y tilt, so +Y tilt corrects +Y error (+1.0f) */
#define SERVO_A_SIGN             (-1.0f)
#define SERVO_B_SIGN             ( 1.0f)

/* Level offsets: the angle the IMU reads when the platform is truly level.
 * Measure with an independent reference (phone inclinometer) and enter here;
 * leave at 0 if the IMU is mounted flat. */
#define X_TRIM_DEG               0.0f
#define Y_TRIM_DEG               0.0f

/* ---- Controller: PI with always-on integral + D from the gyro rate ----
 * Starting values assume ~0.04 deg of platform tilt per us of servo command (g).
 * Rules of thumb (g from your sweep plot):  KP ~ 0.5/g,  KI ~ 4/g,  KD ~ 0.04*KP.
 * Tune order: KP alone -> add KI -> add KD to damp overshoot. */
//#define KP_US_PER_DEG            12.0f      /* us of servo command per deg of error */
//#define KI_US_PER_DEG_S          100.0f     /* us per deg-second */
//#define KD_US_PER_DPS            0.5f       /* us per deg/s of rotation rate */
//#define INTEGRAL_LIMIT_US        450.0f

#define KP_US_PER_DEG        24.0f
#define KI_US_PER_DEG_S      100.0f
#define KD_US_PER_DPS        0.3f
#define INTEGRAL_LIMIT_US    250.0f

#define RATE_LP_ALPHA            0.30f      /* first-order filter on the gyro rate used for D (~5.7 Hz) */

/* Hold-in-band: while the error is inside this band the servo command is frozen
 * (no P, I or D action), so sensor noise and vibration cannot reach the servo.
 * Entering at ENTER and leaving at EXIT stops the hold flickering on and off.
 * Widen the band if it still buzzes; narrow it if the platform rests visibly off level. */
#define HOLD_ENTER_DEG           0.6f
#define HOLD_EXIT_DEG            0.7f
#define MAX_SLEW_STEP_US         50U        /* per 10 ms tick = ~4000 us/s */

/* Stall detection tuning */
#define STALL_WINDOW_TICKS       20U        /* ~200 ms evaluation window */
#define STALL_MIN_ERR_DEG        5.0f       /* Only check stall when tilt error > 5 deg */
#define STALL_MIN_TILT_DEG       0.4f       /* Minimum expected recovery motion in window */
#define STALL_TRIPS_REQUIRED     3U         /* ~0.6 s persistent stall before cut */

typedef enum {
	CTRL_IDLE = 0U,
	CTRL_ACTIVE = 1U,
	CTRL_STOPPED_USER = 2U,
	CTRL_STOPPED_STALL = 4U
} ctrl_state_t;
static ctrl_state_t state;

typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
	int16_t gx;
	int16_t gy;
	int16_t gz;
} mpu6050_raw_t;

static volatile uint8_t tick;
ISR(TIMER2_COMPA_vect) { tick = 1U; }

static void tick_init(void) {
	TCCR2A = (1 << WGM21);                              // CTC mode
	TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);   // clk/1024 = 15625 Hz
	OCR2A  = 155;                                       // 156 counts -> 100.16 Hz
	TIMSK2 = (1 << OCIE2A);
}

static uint8_t sw0_pressed_event(void) {
	static uint8_t stable_state = 1U;
	static uint8_t bounce_cnt = 0U;

	uint8_t raw = ((PINB & (1 << PB7)) == 0U) ? 0U : 1U;

	if (raw == stable_state) {
		bounce_cnt = 0U;
		return 0U;
	}

	bounce_cnt++;
	if (bounce_cnt >= 3U) {             // ~30 ms debounce at 100 Hz
		stable_state = raw;
		bounce_cnt = 0U;
		if (stable_state == 0U) {
			return 1U;
		}
	}
	return 0U;
}

static uint16_t clamp_u16(float val, uint16_t min_us, uint16_t max_us) {
	if (val <= (float)min_us) return min_us;
	if (val >= (float)max_us) return max_us;
	return (uint16_t)(val + 0.5f);
}

static float clamp_f(float val, float min_v, float max_v) {
	if (val < min_v) return min_v;
	if (val > max_v) return max_v;
	return val;
}

static void send_int16_le(int16_t v) {
	uint16_t u = (uint16_t)v;
	UART_putc((char)(u & 0xFFU));
	UART_putc((char)((u >> 8) & 0xFFU));
}

/* Frame layout is unchanged (3 x angle, 2 x servo us, state), so the Data Streamer
 * configuration for the plotter still matches. */
static void send_tilt_frame(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg) {
	UART_putc((char)0x03U);
	send_int16_le(x_cdeg);
	send_int16_le(y_cdeg);
	send_int16_le(z_cdeg);
	send_int16_le(servo_a_get_us());
	send_int16_le(servo_b_get_us());
	UART_putc((char)state);
	UART_putc((char)0xFCU);
}

static uint8_t mpu6050_read_raw(mpu6050_raw_t *out) {
	uint8_t raw[14];
	if (!i2c0_read_bytes(MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, 14U)) {
		return 0U;
	}

	/* IMU is mounted upside-down (rotated 180 deg about X): negate ay, az, gy, gz */
	out->ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
	out->ay = (-1 * (int16_t)(((uint16_t)raw[2] << 8) | raw[3]));
	out->az = (-1 * (int16_t)(((uint16_t)raw[4] << 8) | raw[5]));
	out->gx = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
	out->gy = (-1 * (int16_t)(((uint16_t)raw[10] << 8) | raw[11]));
	out->gz = (-1 * (int16_t)(((uint16_t)raw[12] << 8) | raw[13]));
	return 1U;
}

static void compute_accel_rp_deg(const mpu6050_raw_t *d, float *roll_deg, float *pitch_deg) {
	float ax = (float)d->ax / ACCEL_LSB_PER_G;
	float ay = (float)d->ay / ACCEL_LSB_PER_G;
	float az = (float)d->az / ACCEL_LSB_PER_G;

	*roll_deg  = atan2f(ay, az) * RAD_TO_DEG;
	*pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

static void cut_servos(void) {
	servo_a_stop();
	servo_b_stop();
}

/* Hold-in-band with hysteresis: returns 1 while the axis should keep its last command. */
static uint8_t update_hold(uint8_t hold, float err_deg) {
	float a = fabsf(err_deg);
	if (hold) {
		return (a < HOLD_EXIT_DEG) ? 1U : 0U;
	}
	return (a < HOLD_ENTER_DEG) ? 1U : 0U;
}

/* One axis of PI + D control. err_deg is the tilt error (setpoint 0), rate_dps is the
 * filtered gyro rate on that axis (the derivative of err_deg). The integral is always
 * active, so the command keeps moving until the platform is level. It is held (not
 * wound) while the output is pinned at a servo limit. */
static uint16_t axis_ctrl(float *integ, float err_deg, float rate_dps, float sign,
                          uint16_t mid, uint16_t lo, uint16_t hi)
{
	float pd = sign * (KP_US_PER_DEG * err_deg + KD_US_PER_DPS * rate_dps);

	float di = sign * KI_US_PER_DEG_S * err_deg * TICK_DT_S;

	float i_new = clamp_f(*integ + di, -INTEGRAL_LIMIT_US, INTEGRAL_LIMIT_US);
	float cmd   = (float)mid + pd + i_new;

	/* Anti-windup: do not integrate further into a limit */
	if ((cmd > (float)hi && di > 0.0f) || (cmd < (float)lo && di < 0.0f)) {
		i_new = *integ;
		cmd   = (float)mid + pd + i_new;
	}

	*integ = i_new;
	return clamp_u16(cmd, lo, hi);
}

int main(void) {
	mpu6050_raw_t imu;

	sw0_init();
	servo_pwm_init();
	cut_servos();               // Start idle until first SW0 press

	UART_init(57600);
	i2c0_init_100k();
	tick_init();
	sei();

	/* Wake MPU-6050 and select X-gyro PLL */
	i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U);
	_delay_ms(100);
	i2c0_write_reg(MPU6050_ADDR, 0x1AU, 0x04U);  // ~21 Hz DLPF (was 0x03, 44 Hz), 1 kHz internal rate
	i2c0_write_reg(MPU6050_ADDR, 0x19U, 9U);     // 100 Hz sample rate

	/* Gyro bias calibration (hold platform still during startup) */
	int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
	uint8_t valid_samples = 0U;

	for (uint8_t i = 0U; i < CAL_SAMPLES; i++) {
		if (mpu6050_read_raw(&imu)) {
			sum_gx += imu.gx;
			sum_gy += imu.gy;
			sum_gz += imu.gz;
			valid_samples++;
		}
		_delay_ms(20);
	}

	float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;
	if (valid_samples > 0U) {
		gx_bias = (float)sum_gx / (float)valid_samples;
		gy_bias = (float)sum_gy / (float)valid_samples;
		gz_bias = (float)sum_gz / (float)valid_samples;
	}

	float est_x_deg = 0.0f, est_y_deg = 0.0f, est_z_deg = 0.0f;
	if (mpu6050_read_raw(&imu)) {
		compute_accel_rp_deg(&imu, &est_x_deg, &est_y_deg);
	}

	state = CTRL_IDLE;
	float integ_a_us = 0.0f;
	float integ_b_us = 0.0f;

	/* Filtered gyro rates for the D term, and per-axis hold-in-band state */
	float rate_x_f = 0.0f, rate_y_f = 0.0f;
	uint8_t hold_a = 0U, hold_b = 0U;
	uint16_t tgt_a = servo_a_get_us();
	uint16_t tgt_b = servo_b_get_us();

	/* Stall detector state */
	uint8_t win_ticks = 0U;
	uint8_t stall_strikes = 0U;
	float win_start_x = est_x_deg;
	float win_start_y = est_y_deg;

	while (1) {
		while (!tick) { }
		tick = 0U;

		float gx_dps = 0.0f, gy_dps = 0.0f;

		/* 1. Read MPU-6050 and update the complementary filter */
		uint8_t imu_ok = mpu6050_read_raw(&imu);
		if (imu_ok) {
			float acc_roll_deg = 0.0f, acc_pitch_deg = 0.0f;
			compute_accel_rp_deg(&imu, &acc_roll_deg, &acc_pitch_deg);

			gx_dps = ((float)imu.gx - gx_bias) / GYRO_LSB_PER_DPS;
			gy_dps = ((float)imu.gy - gy_bias) / GYRO_LSB_PER_DPS;
			float gz_dps = ((float)imu.gz - gz_bias) / GYRO_LSB_PER_DPS;

			rate_x_f += RATE_LP_ALPHA * (gx_dps - rate_x_f);
			rate_y_f += RATE_LP_ALPHA * (gy_dps - rate_y_f);

			est_x_deg = COMP_ALPHA * (est_x_deg + gx_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_roll_deg;
			est_y_deg = COMP_ALPHA * (est_y_deg + gy_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_pitch_deg;
			est_z_deg += gz_dps * TICK_DT_S;

			/* Keep yaw within +-180 deg so the centidegree cast cannot overflow int16 */
			if (est_z_deg > 180.0f)       est_z_deg -= 360.0f;
			else if (est_z_deg < -180.0f) est_z_deg += 360.0f;
		}

		/* 2. SW0 toggles self-levelling ON / OFF */
		if (sw0_pressed_event()) {
			if (state != CTRL_ACTIVE) {
				state = CTRL_ACTIVE;
				integ_a_us = 0.0f;
				integ_b_us = 0.0f;
				hold_a = 0U;
				hold_b = 0U;
				tgt_a = servo_a_get_us();
				tgt_b = servo_b_get_us();
				win_ticks = 0U;
				stall_strikes = 0U;
				win_start_x = est_x_deg;
				win_start_y = est_y_deg;
			} else {
				state = CTRL_STOPPED_USER;
				cut_servos();
			}
		}

		/* 3. Closed-loop X/Y self-levelling control (runs before telemetry so the
		 *    servo command is not delayed by the UART transmit time) */
		if (state == CTRL_ACTIVE) {
			float err_x = est_x_deg - X_TRIM_DEG;
			float err_y = est_y_deg - Y_TRIM_DEG;

			hold_a = update_hold(hold_a, err_x);
			hold_b = update_hold(hold_b, err_y);

			if (!hold_a) {
				tgt_a = axis_ctrl(&integ_a_us, err_x, rate_x_f, SERVO_A_SIGN,
				                  SERVO_A_MID_SAFE_US, SERVO_A_MIN_SAFE_US, SERVO_A_MAX_SAFE_US);
			}
			if (!hold_b) {
				tgt_b = axis_ctrl(&integ_b_us, err_y, rate_y_f, SERVO_B_SIGN,
				                  SERVO_B_MID_SAFE_US, SERVO_B_MIN_SAFE_US, SERVO_B_MAX_SAFE_US);
			}

			servo_a_step_toward(tgt_a, MAX_SLEW_STEP_US);
			servo_b_step_toward(tgt_b, MAX_SLEW_STEP_US);

			/* 4. Stall detection: large sustained tilt error with almost no tilt recovery */
			if (win_ticks == 0U) {
				win_start_x = est_x_deg;
				win_start_y = est_y_deg;
			}
			win_ticks++;

			if (win_ticks >= STALL_WINDOW_TICKS) {
				float dx = fabsf(est_x_deg - win_start_x);
				float dy = fabsf(est_y_deg - win_start_y);
				uint8_t large_err = (fabsf(err_x) > STALL_MIN_ERR_DEG) ||
				                    (fabsf(err_y) > STALL_MIN_ERR_DEG);

				if (large_err && dx < STALL_MIN_TILT_DEG && dy < STALL_MIN_TILT_DEG) {
					stall_strikes++;
					if (stall_strikes >= STALL_TRIPS_REQUIRED) {
						state = CTRL_STOPPED_STALL;
						cut_servos();
					}
				} else if (stall_strikes > 0U) {
					stall_strikes--;
				}

				win_ticks = 0U;
			}
		}

		/* 5. Telemetry last: it reports the servo values and state after this tick's update */
		if (imu_ok) {
			send_tilt_frame(
				(int16_t)(est_x_deg * 100.0f),
				(int16_t)(est_y_deg * 100.0f),
				(int16_t)(est_z_deg * 100.0f)
			);
		}
	}
}