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
#include <avr/wdt.h>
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

/* Stepping & target increment settings */
#define TARGET_STEP_US           50U
#define SERVO_SLEW_STEP_US       3U         /* Gentle per-tick step toward target_us */

/* Stall detection tuning */
#define STALL_WINDOW_TICKS       35U        /* ~350 ms evaluation window */
#define STALL_MIN_PULSE_US       25U        /* Servo must step by at least this much */
#define STALL_MIN_TILT_DEG       0.6f       /* Expected minimum tilt change in window */
#define STALL_TRIPS_REQUIRED     2U         /* Consecutive stalled windows before cut */

typedef enum {
	TEST_IDLE = 0U,
	TEST_ACTIVE,
	TEST_STOPPED_STALL
} test_state_t;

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

/* Returns 1 once per debounced button press */
static uint8_t sw0_pressed_event(void) {
	static uint8_t stable_state = 1U;   // 1 = released, 0 = pressed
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

static uint16_t clamp_target_us(uint16_t target_us) {
	if (target_us > SERVO_MAX_US) {
		return SERVO_MAX_US;
	}
	return target_us;
}

static uint8_t mpu6050_read_raw(mpu6050_raw_t *out) {
	uint8_t raw[14];
	if (!i2c0_read_bytes(MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, 14U)) {
		return 0U;
	}

	out->ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
	out->ay = -1 * (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
	out->az = -1 * (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
	out->gx = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
	out->gy = -1 * (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
	out->gz = -1 * (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

	/* Apply axis transform here if MPU-6050 is mounted upside-down */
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

int main(void) {
	mpu6050_raw_t imu;

	sw0_init();
	servo_pwm_init();
	cut_servos();               // Start idle with servos stopped until first SW0 press

	UART_init(57600);
	i2c0_init_100k();
	tick_init();
	sei();

	/* Wake MPU-6050 and select X-gyro PLL */
	i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U);
	_delay_ms(100);
	i2c0_write_reg(MPU6050_ADDR, 0x1AU, 0x03U);  // ~44 Hz DLPF, 1 kHz internal rate
	i2c0_write_reg(MPU6050_ADDR, 0x19U, 9U);     // 1 kHz / (1 + 9) = 100 Hz sample rate

	/* Gyro bias calibration (board held steady at startup) */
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

	test_state_t state = TEST_IDLE;
	uint16_t target_us = clamp_target_us(SERVO_MID_US);

	/* Stall detector state */
	uint8_t win_ticks = 0U;
	uint8_t stall_strikes = 0U;
	uint16_t win_start_pulse_a = SERVO_MID_US;
	float win_start_x = est_x_deg;
	float win_start_y = est_y_deg;

	while (1) {
		while (!tick) { }
		tick = 0U;
		
		/* 1. Always read MPU-6050 and stream Data Visualizer frame */
		if (mpu6050_read_raw(&imu)) {
			float acc_roll_deg = 0.0f, acc_pitch_deg = 0.0f;
			compute_accel_rp_deg(&imu, &acc_roll_deg, &acc_pitch_deg);

			float gx_dps = ((float)imu.gx - gx_bias) / GYRO_LSB_PER_DPS;
			float gy_dps = ((float)imu.gy - gy_bias) / GYRO_LSB_PER_DPS;
			float gz_dps = ((float)imu.gz - gz_bias) / GYRO_LSB_PER_DPS;

			est_x_deg = COMP_ALPHA * (est_x_deg + gx_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_roll_deg;
			est_y_deg = COMP_ALPHA * (est_y_deg + gy_dps * TICK_DT_S) + (1.0f - COMP_ALPHA) * acc_pitch_deg;
			est_z_deg += gz_dps * TICK_DT_S;

			send_tilt_frame(
			(int16_t)(est_x_deg),
			(int16_t)(est_y_deg),
			(int16_t)(est_z_deg)
			);
		}

		/* 2. Handle SW0 presses: 1st press starts at SERVO_MID_US; next presses add +50 us */
		if (sw0_pressed_event()) {
			if (state == TEST_IDLE) {
				state = TEST_ACTIVE;
				target_us = clamp_target_us(SERVO_MID_US);
				win_ticks = 0U;
				stall_strikes = 0U;
				win_start_pulse_a = servo_a_get_us();
				win_start_x = est_x_deg;
				win_start_y = est_y_deg;
				} else if (state == TEST_ACTIVE) {
				if (target_us >= (SERVO_MIN_US + TARGET_STEP_US)) {
					target_us = (uint16_t)(target_us - TARGET_STEP_US);
					} else {
					target_us = SERVO_MIN_US;
				}
				system_status = target_us/10;
			}
		}

		/* 3. Step Servo A toward target_us and check for stalls while active */
		if (state == TEST_ACTIVE) {
			servo_b_set_us(SERVO_MID_US);
			servo_a_step_toward(target_us, SERVO_SLEW_STEP_US);

			if (win_ticks == 0U) {
				win_start_pulse_a = servo_a_get_us();
				win_start_x = est_x_deg;
				win_start_y = est_y_deg;
			}
			win_ticks++;

			/*
			if (win_ticks >= STALL_WINDOW_TICKS) {
				uint16_t cur_pulse = servo_a_get_us();
				uint16_t pulse_delta = (cur_pulse > win_start_pulse_a)
				? (cur_pulse - win_start_pulse_a)
				: (win_start_pulse_a - cur_pulse);

				float dx = fabsf(est_x_deg - win_start_x);
				float dy = fabsf(est_y_deg - win_start_y);

				if (pulse_delta >= STALL_MIN_PULSE_US &&
				dx < STALL_MIN_TILT_DEG &&
				dy < STALL_MIN_TILT_DEG) {
					stall_strikes++;
					if (stall_strikes >= STALL_TRIPS_REQUIRED) {
						state = TEST_STOPPED_STALL;
						cut_servos();
					}
					} else if (stall_strikes > 0U) {
					stall_strikes--;
				}

				win_ticks = 0U;
			}
			*/
		}
	}
}