/*
 * MPU6050.h  -  driver for the MPU-6050 gyro / accelerometer (I2C).
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

// 0x68 is the sensor's 7-bit I2C address (with AD0 pin low)
#define MPU6050_ADDR              0x68U

// Register map
#define MPU6050_REG_SMPLRT_DIV    0x19U		// sample-rate divider
#define MPU6050_REG_CONFIG        0x1AU		// digital low-pass filter setting
#define MPU6050_REG_GYRO_CONFIG   0x1BU		// gyro full-scale range
#define MPU6050_REG_ACCEL_CONFIG  0x1CU		// accelerometer full-scale range
#define MPU6050_REG_ACCEL_XOUT_H  0x3BU		// first data register
#define MPU6050_REG_PWR_MGMT_1    0x6BU		// power / clock source
#define MPU6050_REG_WHO_AM_I      0x75U		// identity register (reads 0x68)

// Values written by mpu6050_configure()
#define MPU_PWR_WAKE_GYRO_PLL     0x01U		// clear sleep bit, X-gyro PLL clock
#define MPU_DLPF_21HZ             0x04U		// ~21 Hz accel / 20 Hz gyro filter
#define MPU_SMPLRT_DIV_100HZ      9U		// 1000 Hz / (1 + 9) = 100 Hz
#define MPU_GYRO_FS_250DPS        0x00U		// +-250 deg/s
#define MPU_ACCEL_FS_2G           0x00U		// +-2 g

// Raw 16-bit sensor counts to physical units. 
#define ACCEL_LSB_PER_G           16384.0f	// At +-2 g range : 16384 counts per g
#define GYRO_LSB_PER_DPS          131.0f	// At +-250 deg/s : 131 counts per deg/s

// One raw sample
typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} mpu6050_raw_t;

// Returns 1 if the sensor answered on I2C bus
uint8_t mpu6050_present(void);

// Wakes sensor and sets filter, sample rate and ranges
uint8_t mpu6050_configure(void);

// Reads one sample
uint8_t mpu6050_read_raw(mpu6050_raw_t *out);

// Roll (about X) and pitch (about Y) in degrees from the direction of  gravity
void mpu6050_accel_angles_deg(const mpu6050_raw_t *d, float *roll_deg, float *pitch_deg);

// Frees hung I2C bus and re-configures the sensor afterwards
void mpu6050_recover(void);

#endif /* MPU6050_H */
