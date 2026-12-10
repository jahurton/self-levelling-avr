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
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdint.h>
#include <math.h>
#include "drivers/GPIO.h"
#include "drivers/UART0.h"

/* MPU-6050 I2C address & registers */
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
#define SERVO_A_MIN_SAFE_US      700U
#define SERVO_A_MID_SAFE_US      1500U
#define SERVO_A_MAX_SAFE_US      2200U

#define SERVO_B_MIN_SAFE_US      700U
#define SERVO_B_MID_SAFE_US      1500U
#define SERVO_B_MAX_SAFE_US      2200U

/* Feedback polarity:
 * +ServoA -> +X tilt, so -X tilt corrects +X error (-1.0f)
 * +ServoB -> -Y tilt, so +Y tilt corrects +Y error (+1.0f) */
#define SERVO_A_SIGN             (-1.0f)
#define SERVO_B_SIGN             ( 1.0f)

/* Level offsets (enter non-zero trim if IMU mounting is slightly angled) */
#define X_TRIM_DEG               0.0f
#define Y_TRIM_DEG               0.0f

/* Default PID & deadband parameters (editable live via UART) */
#define DEFAULT_KP_US_PER_DEG    24.0f
#define DEFAULT_KI_US_PER_DEG_S  170.0f
#define DEFAULT_KD_US_PER_DPS    0.7f
#define DEFAULT_INT_LIMIT_US     700.0f

#define RATE_LP_ALPHA            0.30f      /* First-order gyro rate LPF (~5.7 Hz) */

/* Hold-in-band with hysteresis */
#define HOLD_ENTER_DEG           0.6f
#define HOLD_EXIT_DEG            0.7f
#define MAX_SLEW_STEP_US         50U        /* per 10 ms tick */

/* Stall detection tuning */
#define STALL_WINDOW_TICKS       20U        /* ~200 ms evaluation window */
#define STALL_MIN_ERR_DEG        5.0f       /* Check stall when tilt error > 5 deg */
#define STALL_MIN_TILT_DEG       0.2f       /* Minimum expected recovery motion */
#define STALL_TRIPS_REQUIRED     3U         /* ~0.6 s persistent stall before cut */

/* Polling sleep tuning */
#define SLEEP_INACTIVITY_TICKS   500U       /* 5.0 s settled before entering sleep */
#define WAKE_TILT_THRESH_DEG     1.5f       /* Wake if tilted > 1.5 deg from sleep angle */
#define WAKE_GYRO_THRESH_RAW     400        /* Wake if angular rate > ~3 deg/s */

typedef enum {
	CTRL_IDLE = 0U,
	CTRL_ACTIVE,
	CTRL_MANUAL,
	CTRL_STOPPED_USER,
	CTRL_STOPPED_STALL,
	CTRL_SLEEP
} ctrl_state_t;

typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
	int16_t gx;
	int16_t gy;
	int16_t gz;
} mpu6050_raw_t;

typedef struct {
	float kp_us_per_deg;
	float ki_us_per_deg_s;
	float kd_us_per_dps;
	float integral_limit_us;
	int16_t op_mode;
	uint16_t manual_a_us;
	uint16_t manual_b_us;
} ctrl_params_t;

static ctrl_state_t state = CTRL_IDLE;
static ctrl_state_t wake_state = CTRL_ACTIVE;

static ctrl_params_t params = {
	.kp_us_per_deg     = DEFAULT_KP_US_PER_DEG,
	.ki_us_per_deg_s   = DEFAULT_KI_US_PER_DEG_S,
	.kd_us_per_dps     = DEFAULT_KD_US_PER_DPS,
	.integral_limit_us = DEFAULT_INT_LIMIT_US,
	.op_mode           = 0,
	.manual_a_us       = SERVO_A_MID_SAFE_US,
	.manual_b_us       = SERVO_B_MID_SAFE_US
};

static volatile uint8_t tick = 0U;
ISR(TIMER2_COMPA_vect) { tick = 1U; }

/* Wakes CPU from SLEEP_MODE_PWR_DOWN every 125 ms */
ISR(WDT_vect) { }
	
ISR(PCINT0_vect) {
	/* Wakes CPU from SLEEP_MODE_PWR_DOWN on SW0 edge; sw0_pressed_event() handles debouncing */
}

/* --- Utility & Hardware Helpers --- */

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

static void cut_servos(void) {
	servo_a_stop();
	servo_b_stop();
}

static uint8_t wake_ramp_ticks = 100U;

static void tick_init(void) {
	TCCR2A = (1 << WGM21);                              /* CTC mode */
	TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);   /* clk/1024 = 15625 Hz */
	OCR2A  = 155;                                       /* 156 counts -> 100.16 Hz */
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
	if (bounce_cnt >= 3U) {             /* ~30 ms debounce at 100 Hz */
		stable_state = raw;
		bounce_cnt = 0U;
		if (stable_state == 0U) {
			return 1U;
		}
	}
	return 0U;
}

/* --- MPU-6050 & I2C Bus Recovery --- */

static void mpu6050_configure(void) {
	i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U); /* Wake, X-gyro PLL */
	i2c0_write_reg(MPU6050_ADDR, 0x1AU, 0x04U);                  /* ~21 Hz DLPF */
	i2c0_write_reg(MPU6050_ADDR, 0x19U, 9U);                     /* 100 Hz sample rate */
}

static void i2c0_recover_and_reinit_mpu(void) {
	TWCR0 = 0U;

	DDRC  &= ~(1 << PC4);
	PORTC |=  (1 << PC4) | (1 << PC5);
	DDRC  |=  (1 << PC5);
	_delay_us(10);

	for (uint8_t i = 0U; i < 9U; i++) {
		if ((PINC & (1 << PC4)) != 0U) {
			break;
		}
		PORTC &= ~(1 << PC5);
		_delay_us(10);
		PORTC |=  (1 << PC5);
		_delay_us(10);
	}

	PORTC &= ~(1 << PC4);
	DDRC  |=  (1 << PC4);
	_delay_us(10);
	PORTC |=  (1 << PC5);
	_delay_us(10);
	PORTC |=  (1 << PC4);
	_delay_us(10);

	DDRC  &= ~((1 << PC4) | (1 << PC5));
	PORTC |=  (1 << PC4) | (1 << PC5);

	i2c0_init_100k();
	mpu6050_configure();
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

/* --- Watchdog Polling Sleep --- */

static void wdt_enable_125ms_irq(void) {
	cli();
	wdt_reset();
	MCUSR &= ~(1 << WDRF);
	WDTCSR |= (1 << WDCE) | (1 << WDE);
	WDTCSR  = (1 << WDIE) | (1 << WDP1) | (1 << WDP0);
	sei();
}

static void wdt_disable_irq(void) {
	cli();
	wdt_reset();
	MCUSR &= ~(1 << WDRF);
	WDTCSR |= (1 << WDCE) | (1 << WDE);
	WDTCSR  = 0x00U;
	sei();
}

static ctrl_state_t enter_polling_sleep(float sleep_x_deg, float sleep_y_deg,
                                        float gx_bias, float gy_bias,
                                        float *out_x_deg, float *out_y_deg,
                                        ctrl_state_t resume_state)
{
	mpu6050_raw_t sample;
	cut_servos();

	/* Enable PCINT7 (PB7 / SW0) so button presses wake immediately */
	PCMSK0 |= (1 << PCINT7);
	PCIFR   = (1 << PCIF0);
	PCICR  |= (1 << PCIE0);

	wdt_enable_125ms_irq();

	while (1) {
		set_sleep_mode(SLEEP_MODE_PWR_DOWN);
		cli();
		sleep_enable();
		sei();
		sleep_cpu();
		sleep_disable();

		/* 1. Check if SW0 (PB7) was pressed */
		if ((PINB & (1 << PB7)) == 0U) {
			break;
		}

		/* 2. Poll MPU-6050 for tilt change or rotational bump */
		if (mpu6050_read_raw(&sample)) {
			float acc_x = 0.0f, acc_y = 0.0f;
			compute_accel_rp_deg(&sample, &acc_x, &acc_y);

			int16_t gx_net = (int16_t)(sample.gx - (int16_t)gx_bias);
			int16_t gy_net = (int16_t)(sample.gy - (int16_t)gy_bias);
			if (gx_net < 0) gx_net = -gx_net;
			if (gy_net < 0) gy_net = -gy_net;

			if ((fabsf(acc_x - sleep_x_deg) > WAKE_TILT_THRESH_DEG) ||
			    (fabsf(acc_y - sleep_y_deg) > WAKE_TILT_THRESH_DEG) ||
			    (gx_net > WAKE_GYRO_THRESH_RAW) ||
			    (gy_net > WAKE_GYRO_THRESH_RAW)) {
				*out_x_deg = acc_x;
				*out_y_deg = acc_y;
				break;
			}
		}
	}

	wdt_disable_irq();
	PCICR &= ~(1 << PCIE0);
	wake_ramp_ticks = 100U;
	return resume_state;
}

/* --- Dashboard UART Commands & PID Control --- */

static uart_cmd_t cmd;

static void apply_dashboard_commands(ctrl_params_t *p, ctrl_state_t *st,
                                     float *integ_a_us, float *integ_b_us)
{
	while (UART_poll_command(&cmd)) {
		if (cmd.valid) {
			p->kp_us_per_deg     = (cmd.kp / 10.0f);
			p->ki_us_per_deg_s   = (cmd.ki / 10.0f);
			p->kd_us_per_dps     = (cmd.kd / 10.0f);
			p->integral_limit_us = (cmd.int_limit / 10.0f);
			p->op_mode           = cmd.op_mode;

			if (cmd.manual_en) {
				p->manual_a_us = clamp_u16(cmd.servo_a, SERVO_A_MIN_SAFE_US, SERVO_A_MAX_SAFE_US);
				p->manual_b_us = clamp_u16(cmd.servo_b, SERVO_B_MIN_SAFE_US, SERVO_B_MAX_SAFE_US);
				*st = CTRL_MANUAL;
			} else if (*st == CTRL_MANUAL) {
				*integ_a_us = 0.0f;
				*integ_b_us = 0.0f;
				*st = CTRL_ACTIVE;
			}
		}
	}
}

static uint8_t update_hold(uint8_t hold, float err_deg) {
	float a = fabsf(err_deg);
	if (hold) {
		return (a < HOLD_EXIT_DEG) ? 1U : 0U;
	}
	return (a < HOLD_ENTER_DEG) ? 1U : 0U;
}

static uint16_t axis_ctrl(float *integ, float err_deg, float rate_dps, float sign,
                          uint16_t mid, uint16_t lo, uint16_t hi)
{
	float pd = sign * (params.kp_us_per_deg * err_deg + params.kd_us_per_dps * rate_dps);
	float di = sign * params.ki_us_per_deg_s * err_deg * TICK_DT_S;

	float i_new = clamp_f(*integ + di, -params.integral_limit_us, params.integral_limit_us);
	float cmd_us = (float)mid + pd + i_new;

	/* Anti-windup: do not integrate further into a limit */
	if ((cmd_us > (float)hi && di > 0.0f) || (cmd_us < (float)lo && di < 0.0f)) {
		i_new = *integ;
		cmd_us = (float)mid + pd + i_new;
	}

	*integ = i_new;
	return clamp_u16(cmd_us, lo, hi);
}

/* --- Main Control Loop --- */

int main(void) {
	wdt_disable(); /* Clear WDT in case WDE remained active across reset */

	mpu6050_raw_t imu;

	sw0_init();
	servo_pwm_init();
	cut_servos();               /* Start idle until first SW0 press */

	UART_init(57600);
	i2c0_init_100k();
	tick_init();
	sei();

	mpu6050_configure();
	_delay_ms(100);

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

	float rate_x_f = 0.0f, rate_y_f = 0.0f;
	uint8_t hold_a = 0U, hold_b = 0U;
	uint16_t tgt_a = servo_a_get_us();
	uint16_t tgt_b = servo_b_get_us();

	uint8_t win_ticks = 0U;
	uint8_t stall_strikes = 0U;
	float win_start_x = est_x_deg;
	float win_start_y = est_y_deg;

	uint8_t i2c_fail_streak = 0U;
	uint16_t settled_ticks = 0U;

	while (1) {
		while (!tick) { }
		tick = 0U;

		/* Handle Power-Down Polling Sleep if entered on previous tick */
		if (state == CTRL_SLEEP) {
			_delay_ms(5); /* Allow final CTRL_SLEEP telemetry frame to finish shifting out */
			state = enter_polling_sleep(est_x_deg, est_y_deg, gx_bias, gy_bias,
			                            &est_x_deg, &est_y_deg, wake_state);
			hold_a = 0U;
			hold_b = 0U;
			integ_a_us = 0.0f;
			integ_b_us = 0.0f;
			rate_x_f = 0.0f;
			rate_y_f = 0.0f;
			tgt_a = servo_a_get_us();
			tgt_b = servo_b_get_us();
			win_ticks = 0U;
			stall_strikes = 0U;
			settled_ticks = 0U;
			wake_ramp_ticks = 100U;   /* 1.0 s gentle soft-start slew ramp */
			tick = 1U;
			continue;
		}

		float gx_dps = 0.0f, gy_dps = 0.0f;

		/* 1. Read MPU-6050 and update complementary filter */
		uint8_t imu_ok = mpu6050_read_raw(&imu);
		if (imu_ok) {
			i2c_fail_streak = 0U;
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

			if (est_z_deg > 180.0f)       est_z_deg -= 360.0f;
			else if (est_z_deg < -180.0f) est_z_deg += 360.0f;
		} else {
			if (i2c_fail_streak < 255U) {
				i2c_fail_streak++;
			}
			if (i2c_fail_streak >= 2U) {
				i2c0_recover_and_reinit_mpu();
				i2c_fail_streak = 0U;
			}
		}

		/* 2. SW0 toggles self-levelling ON / OFF */
		if (sw0_pressed_event()) {
			if (state != CTRL_ACTIVE) {
				wake_ramp_ticks = 100U;
				state = CTRL_ACTIVE;
				integ_a_us = 0.0f;
				integ_b_us = 0.0f;
				hold_a = 0U;
				hold_b = 0U;
				tgt_a = servo_a_get_us();
				tgt_b = servo_b_get_us();
				win_ticks = 0U;
				stall_strikes = 0U;
				settled_ticks = 0U;
				win_start_x = est_x_deg;
				win_start_y = est_y_deg;
			} else {
				state = CTRL_STOPPED_USER;
				cut_servos();
			}
		}
		
		/* Gentle wakeup: */
		uint16_t slew_step = MAX_SLEW_STEP_US;
		if (wake_ramp_ticks > 0U) {
			/* Linear ramp from 4 us/tick up to MAX_SLEW_STEP_US over 100 ticks (~1.0 s) */
			uint16_t elapsed = 100U - wake_ramp_ticks;
			slew_step = (uint16_t)(4U + ((uint32_t)(MAX_SLEW_STEP_US - 4U) * elapsed) / 100U);
			wake_ramp_ticks--;
		}
		
		/* 3. Manual direct servo positioning from dashboard */
		if (state == CTRL_MANUAL) {
			servo_a_step_toward(params.manual_a_us, slew_step);
			servo_b_step_toward(params.manual_b_us, slew_step);
		}

		/* 4. Closed-loop X/Y self-levelling control */
		if (state == CTRL_ACTIVE) {
			float err_x = est_x_deg - X_TRIM_DEG;
			float err_y = est_y_deg - Y_TRIM_DEG;

			hold_a = update_hold(hold_a, err_x);
			hold_b = update_hold(hold_b, err_y);

			if (hold_a && hold_b) {
				if (settled_ticks < SLEEP_INACTIVITY_TICKS) {
					settled_ticks++;
				}
			} else {
				settled_ticks = 0U;
			}

			if (settled_ticks >= SLEEP_INACTIVITY_TICKS) {
				wake_state = state;
				state = CTRL_SLEEP;
				settled_ticks = 0U;
			}

			if (!hold_a) {
				tgt_a = axis_ctrl(&integ_a_us, err_x, rate_x_f, SERVO_A_SIGN,
				                  SERVO_A_MID_SAFE_US, SERVO_A_MIN_SAFE_US, SERVO_A_MAX_SAFE_US);
			}
			if (!hold_b) {
				tgt_b = axis_ctrl(&integ_b_us, err_y, rate_y_f, SERVO_B_SIGN,
				                  SERVO_B_MID_SAFE_US, SERVO_B_MIN_SAFE_US, SERVO_B_MAX_SAFE_US);
			}

			servo_a_step_toward(tgt_a, slew_step);
			servo_b_step_toward(tgt_b, slew_step);

			/* Stall detection */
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

		/* 5. Telemetry & incoming UART commands */
		UART_send_telemetry(
			(int16_t)(est_x_deg * 100.0f),
			(int16_t)(est_y_deg * 100.0f),
			(int16_t)(est_z_deg * 100.0f),
			servo_a_get_us(),
			servo_b_get_us(),
			imu_ok ? (uint8_t)state : 0xFFU,
			params.op_mode
		);
		apply_dashboard_commands(&params, &state, &integ_a_us, &integ_b_us);
	}
}