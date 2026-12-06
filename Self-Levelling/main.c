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
#include "drivers/GPIO.h"
#include "drivers/UART0.h"

#define MPU6050_ADDR         0x68U
#define MPU6050_REG_WHO_AM_I   0x75U
#define MPU6050_REG_PWR_MGMT_1 0x6BU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU

typedef struct {
	int16_t ax;
	int16_t ay;
	int16_t az;
	int16_t gx;
	int16_t gy;
	int16_t gz;
} mpu6050_raw_t;

static uint8_t mpu6050_read_raw(mpu6050_raw_t *out) {
	uint8_t raw[14];
	if (!i2c0_read_bytes(MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, 14U)) {
		return 0U;
	}

	out->ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
	out->ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
	out->az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
	/* raw[6..7] is temperature */
	out->gx = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
	out->gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
	out->gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);
	return 1U;
}

static void send_int16_le(int16_t v) {
	uint16_t u = (uint16_t)v;
	UART_putc((char)(u & 0xFFU));
	UART_putc((char)((u >> 8) & 0xFFU));
}

static void send_mpu6050_frame(const mpu6050_raw_t *d) {
	UART_putc((char)0x03U); /* Start byte */
	send_int16_le(d->ax);
	send_int16_le(d->ay);
	send_int16_le(d->az);
	send_int16_le(d->gx);
	send_int16_le(d->gy);
	send_int16_le(d->gz);
	UART_putc((char)0xFCU); /* End byte (~0x03 = 0xFC) */
}

int main(void) {
	mpu6050_raw_t imu;

	UART_init(57600);
	i2c0_init_100k();

	/* Wake MPU-6050 from sleep (clear SLEEP bit, select X-gyro PLL clock) */
	if (!i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U)) {
		UART_puts("Failed to wake MPU6050\r\n");
	}

	while (1) {
		if (mpu6050_read_raw(&imu)) {
			send_mpu6050_frame(&imu);
			} else {
			UART_puts("MPU6050 burst read failed\r\n");
		}
		_delay_ms(100);
	}
}