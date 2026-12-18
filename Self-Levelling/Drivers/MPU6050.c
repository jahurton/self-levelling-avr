/*
 * MPU6050.c  -  driver for the MPU-6050 gyro / accelerometer (I2C).
 */

#include "config.h"
#include "MPU6050.h"
#include "I2C.h"

#include <util/delay.h>
#include <math.h>

// Multiply by180 / pi to convert rads to deg
#define RAD_TO_DEG   57.2957795f

/* EXPLANATION: Gyro bias calibration. A gyro at rest should read zero but
 * has a small constant offset (bias). If left uncorrected, integrating it
 * would make the angle drift continuously. So CAL_SAMPLES readings (50
 * samples at 20 ms spacing = 1 s) are averaged while the platform is still,
 * and the average is subtracted from every later reading. */
#define CAL_SAMPLES          50U
#define CAL_MAX_ATTEMPTS     5U
#define CAL_MAX_SPREAD_RAW   200     /* max (highest - lowest) reading, in counts */

/* NEEDS INPUT: CAL_MAX_SPREAD_RAW (200 counts = about 1.5 deg/s peak-to-peak)
 * is a guess. A still sensor with the 20 Hz filter should stay well inside
 * it, but please check with your own hardware: log the spread printed by a
 * quick test and pick a value with a safety margin. If the platform is moved
 * during the whole start-up the last measurement is used anyway, as before. */

// The sensor sends the HIGH byte first, so the value is (high << 8) | low
static int16_t be16(const uint8_t *p) {
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

uint8_t mpu6050_present(void) {
    uint8_t id;
    return i2c0_read_reg(MPU6050_ADDR, MPU6050_REG_WHO_AM_I, &id);
}

/* EXPLANATION: Wakes the MPU-6050 and sets its filter, output rate and
 * ranges. Register 0x6B = 0x01 clears the sleep bit and selects the gyro PLL
 * as clock (the sensor starts in sleep mode); 0x1A = 0x04 enables the digital
 * low-pass filter (about 20 Hz bandwidth); 0x19 = 9 sets the sample-rate
 * divider so the rate is 1000 Hz / (1 + 9) = 100 Hz (with the filter on the
 * gyro output rate is 1 kHz). The two range registers are written with
 * their power-on values on purpose, so the scale factors above no longer
 * depend on defaults. Returns 1 only if every write was acknowledged. */
uint8_t mpu6050_configure(void) {
    uint8_t ok = 1U;
    ok &= i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1,   MPU_PWR_WAKE_GYRO_PLL);
    ok &= i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_CONFIG,       MPU_DLPF_21HZ);
    ok &= i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_SMPLRT_DIV,   MPU_SMPLRT_DIV_100HZ);
    ok &= i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_GYRO_CONFIG,  MPU_GYRO_FS_250DPS);
    ok &= i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_ACCEL_CONFIG, MPU_ACCEL_FS_2G);
    return ok;
}

/* Reads one full sample of 14 bytes starting at register 0x3B
 * bytes 0-5 accelerometer X/Y/Z, bytes 6-7 temperature (skipped), bytes 8-13 gyro X/Y/Z. */
uint8_t mpu6050_read_raw(mpu6050_raw_t *out) {
    uint8_t raw[14];

    if (!i2c0_read_bytes(MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, raw, 14U)) {
        return 0U;
    }

    // The IMU is mounted upside-down, this corrects for that
    out->ax =  be16(&raw[0]);
    out->ay = -be16(&raw[2]);
    out->az = -be16(&raw[4]);
    out->gx =  be16(&raw[8]);
    out->gy = -be16(&raw[10]);
    out->gz = -be16(&raw[12]);
    return 1U;
}

/* Computes roll and pitch in degrees from the direction of gravity (from accelerometer)
 * Roll		= angle about X		= atan2(ay, az)
 * Pitch	= angle about Y		= atan2(-ax, sqrt(ay^2 + az^2))		*/
void mpu6050_accel_angles_deg(const mpu6050_raw_t *d, float *roll_deg, float *pitch_deg) {
    float ax = (float)d->ax / ACCEL_LSB_PER_G;
    float ay = (float)d->ay / ACCEL_LSB_PER_G;
    float az = (float)d->az / ACCEL_LSB_PER_G;

    *roll_deg  = atan2f(ay, az) * RAD_TO_DEG;
    *pitch_deg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
}

// Recovery after an I2C failure
void mpu6050_recover(void) {
    i2c0_bus_recover();
    (void)mpu6050_configure();
}
