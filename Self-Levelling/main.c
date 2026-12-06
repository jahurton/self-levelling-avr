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

/* Loop timing: 20 ms -> 50 Hz */
#define LOOP_DT_MS               20U
#define LOOP_DT_S                0.020f
#define COMP_ALPHA               0.98f
#define CAL_SAMPLES              50U

typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
	int16_t gx;
	int16_t gy;
	int16_t gz;
} mpu6050_raw_t;

static void send_int16_le(int16_t v) {
	uint16_t u = (uint16_t)v;
	UART_putc((char)(u & 0xFFU));
	UART_putc((char)((u >> 8) & 0xFFU));
}

static void send_tilt_frame(int16_t x_cdeg, int16_t y_cdeg, int16_t z_cdeg) {
	UART_putc((char)0x03U);
	send_int16_le(x_cdeg);
	send_int16_le(y_cdeg);
	send_int16_le(z_cdeg);
	UART_putc((char)0xFCU);
}

static uint8_t mpu6050_read_raw(mpu6050_raw_t *out) {
	uint8_t raw[14];
	if (!i2c0_read_bytes(MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, 14U)) {
		return 0U;
	}

	out->ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
	out->ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
	out->az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
	out->gx = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
	out->gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
	out->gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);
	return 1U;
}

static void compute_accel_rp_deg(const mpu6050_raw_t *d, float *roll_deg, float *pitch_deg) {
	float ax = (float)d->ax / ACCEL_LSB_PER_G;
	float ay = (float)d->ay / ACCEL_LSB_PER_G;
	float az = (float)d->az / ACCEL_LSB_PER_G;

	/* Roll around X, Pitch around Y */
	*roll_deg  = atan2f(ay, az) * RAD_TO_DEG;
	*pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

int main(void) {
	mpu6050_raw_t imu;

	UART_init(57600);
	i2c0_init_100k();

	/* Wake MPU-6050 and select X-gyro PLL */
	i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U);
	_delay_ms(100);

	/* Startup calibration: keep board still so current pose becomes (0, 0, 0) */
	int32_t sum_ax = 0, sum_ay = 0, sum_az = 0;
	int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
	uint8_t valid_samples = 0U;

	for (uint8_t i = 0U; i < CAL_SAMPLES; i++) {
		if (mpu6050_read_raw(&imu)) {
			sum_ax += imu.ax;
			sum_ay += imu.ay;
			sum_az += imu.az;
			sum_gx += imu.gx;
			sum_gy += imu.gy;
			sum_gz += imu.gz;
			valid_samples++;
		}
		_delay_ms(20);
	}

	float gx_bias = 0.0f, gy_bias = 0.0f, gz_bias = 0.0f;
	float roll0_deg = 0.0f, pitch0_deg = 0.0f;

	if (valid_samples > 0U) {
		mpu6050_raw_t avg = {
			.ax = (int16_t)(sum_ax / (int32_t)valid_samples),
			.ay = (int16_t)(sum_ay / (int32_t)valid_samples),
			.az = (int16_t)(sum_az / (int32_t)valid_samples),
			.gx = 0,
			.gy = 0,
			.gz = 0
		};
		gx_bias = (float)sum_gx / (float)valid_samples;
		gy_bias = (float)sum_gy / (float)valid_samples;
		gz_bias = (float)sum_gz / (float)valid_samples;

		compute_accel_rp_deg(&avg, &roll0_deg, &pitch0_deg);
	}

	/* Filtered relative angles start at 0 deg */
	float est_x_deg = 0.0f;
	float est_y_deg = 0.0f;
	float est_z_deg = 0.0f;

	while (1) {
		if (mpu6050_read_raw(&imu)) {
			float acc_roll_deg = 0.0f;
			float acc_pitch_deg = 0.0f;
			compute_accel_rp_deg(&imu, &acc_roll_deg, &acc_pitch_deg);

			/* Relative tilt from startup pose */
			float rel_acc_x = acc_roll_deg - roll0_deg;
			float rel_acc_y = acc_pitch_deg - pitch0_deg;

			/* Bias-corrected gyro rates in deg/s */
			float gx_dps = ((float)imu.gx - gx_bias) / GYRO_LSB_PER_DPS;
			float gy_dps = ((float)imu.gy - gy_bias) / GYRO_LSB_PER_DPS;
			float gz_dps = ((float)imu.gz - gz_bias) / GYRO_LSB_PER_DPS;

			/* Complementary filter for X (roll) and Y (pitch) */
			est_x_deg = COMP_ALPHA * (est_x_deg + gx_dps * LOOP_DT_S) + (1.0f - COMP_ALPHA) * rel_acc_x;
			est_y_deg = COMP_ALPHA * (est_y_deg + gy_dps * LOOP_DT_S) + (1.0f - COMP_ALPHA) * rel_acc_y;

			/* Gyro-integrated relative Z angle (starts at 0 at boot) */
			est_z_deg += gz_dps * LOOP_DT_S;

			int16_t out_x = (int16_t)(est_x_deg * 100.0f);
			int16_t out_y = (int16_t)(est_y_deg * 100.0f);
			int16_t out_z = (int16_t)(est_z_deg * 100.0f);

			send_tilt_frame(out_x, out_y, out_z);
		}

		_delay_ms(LOOP_DT_MS);
	}
}