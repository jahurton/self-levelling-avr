/*
 * I2C.c
 *
 * Created: 06/12/2026 23:13:48
 *  Author: JAHurton
 *
 *  Sensor Pinout: INT AD0 XCL XDA SDA SCL GND VCC
 *				   WHT	           GRN BLU BLK RED
 */ 

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include "GPIO.h"
#include <util/delay.h>
#include <avr/io.h>

#define I2C_TIMEOUT_LOOPS 20000U

void mpu6050_configure(void) {
	i2c0_write_reg(MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 0x01U); /* Wake, X-gyro PLL */
	i2c0_write_reg(MPU6050_ADDR, 0x1AU, 0x04U);                  /* ~21 Hz DLPF */
	i2c0_write_reg(MPU6050_ADDR, 0x19U, 9U);                     /* 100 Hz sample rate */
}

static uint8_t twi_wait_twint(void) {
    uint16_t guard = I2C_TIMEOUT_LOOPS;
    while (!(TWCR0 & (1 << TWINT))) {
        if (--guard == 0U) {
            return 0U; /* Timeout */
        }
    }
    return 1U;
}

static uint8_t twi_start(uint8_t sla_rw) {
    TWCR0 = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }

    uint8_t status = TWSR0 & 0xF8U;
    if (status != 0x08U && status != 0x10U) { /* START or REP_START */
        return 0U;
    }

    TWDR0 = sla_rw;
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }

    status = TWSR0 & 0xF8U;
    if (status != 0x18U && status != 0x40U) { /* SLA+W ACK or SLA+R ACK */
        return 0U;
    }
    return 1U;
}

static void twi_stop(void) {
	TWCR0 = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

static uint8_t twi_write_byte(uint8_t byte) {
    TWDR0 = byte;
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    return ((TWSR0 & 0xF8U) == 0x28U) ? 1U : 0U; /* Data byte ACK */
}

static uint8_t twi_read_nack(uint8_t *byte) {
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    if ((TWSR0 & 0xF8U) != 0x58U) { /* Data byte received, NACK returned */
        return 0U;
    }
    *byte = TWDR0;
    return 1U;
}

static uint8_t twi_read_ack(uint8_t *byte) {
	TWCR0 = (1 << TWINT) | (1 << TWEA) | (1 << TWEN);
	if (!twi_wait_twint()) {
		return 0U;
	}
	if ((TWSR0 & 0xF8U) != 0x50U) { /* Data byte received, ACK returned */
		return 0U;
	}
	*byte = TWDR0;
	return 1U;
}

uint8_t i2c0_read_bytes(uint8_t dev_addr_7bit, uint8_t start_reg, uint8_t *buf, uint8_t len) {
	if (len == 0U || buf == 0) {
		return 0U;
	}

	if (!twi_start((uint8_t)(dev_addr_7bit << 1))) {
		twi_stop();
		return 0U;
	}
	if (!twi_write_byte(start_reg)) {
		twi_stop();
		return 0U;
	}
	if (!twi_start((uint8_t)((dev_addr_7bit << 1) | 0x01U))) {
		twi_stop();
		return 0U;
	}

	for (uint8_t i = 0U; i < len; i++) {
		uint8_t ok = (i + 1U < len) ? twi_read_ack(&buf[i]) : twi_read_nack(&buf[i]);
		if (!ok) {
			twi_stop();
			return 0U;
		}
	}

	twi_stop();
	return 1U;
}

/* Releases a stuck I2C slave (SDA held low), resets TWI0, and re-wakes MPU-6050 */
void i2c0_recover_and_reinit_mpu(void) {
	/* 1. Disable TWI0 hardware so we can bit-bang PC4 (SDA0) and PC5 (SCL0) */
	TWCR0 = 0U;

	/* SDA0 (PC4) as input with pull-up; SCL0 (PC5) as output driven high */
	DDRC  &= ~(1 << PC4);
	PORTC |=  (1 << PC4) | (1 << PC5);
	DDRC  |=  (1 << PC5);
	_delay_us(10);

	/* 2. Toggle SCL0 up to 9 times until MPU-6050 releases SDA0 high */
	for (uint8_t i = 0U; i < 9U; i++) {
		if ((PINC & (1 << PC4)) != 0U) {
			break;
		}
		PORTC &= ~(1 << PC5);
		_delay_us(10);
		PORTC |=  (1 << PC5);
		_delay_us(10);
	}

	/* 3. Generate a clean manual STOP condition (SDA low -> high while SCL high) */
	PORTC &= ~(1 << PC4);
	DDRC  |=  (1 << PC4);
	_delay_us(10);
	PORTC |=  (1 << PC5);
	_delay_us(10);
	PORTC |=  (1 << PC4);
	_delay_us(10);

	/* Release pins back to inputs with pull-ups before enabling TWI0 */
	DDRC  &= ~((1 << PC4) | (1 << PC5));
	PORTC |=  (1 << PC4) | (1 << PC5);

	/* 4. Re-enable TWI0 peripheral and restore MPU-6050 registers */
	i2c0_init_100k();
	mpu6050_configure();
}

void i2c0_init_100k(void) {
    /* Enable internal pull-ups on PC4 (SDA0) and PC5 (SCL0) as a baseline;
       external pull-ups (e.g., 4.7k to 3.3V/VCC) are recommended if lines are long */
    PORTC |= (1 << PC4) | (1 << PC5);

    TWSR0 = 0x00U; /* Prescaler = 1 */
    TWBR0 = 72U;   /* 100 kHz at 16 MHz F_CPU */
    TWCR0 = (1 << TWEN);
}

uint8_t i2c0_write_reg(uint8_t dev_addr_7bit, uint8_t reg_addr, uint8_t data) {
    if (!twi_start((uint8_t)(dev_addr_7bit << 1))) {
        twi_stop();
        return 0U;
    }
    if (!twi_write_byte(reg_addr) || !twi_write_byte(data)) {
        twi_stop();
        return 0U;
    }
    twi_stop();
    return 1U;
}

uint8_t i2c0_read_reg(uint8_t dev_addr_7bit, uint8_t reg_addr, uint8_t *data) {
    if (!twi_start((uint8_t)(dev_addr_7bit << 1))) {
        twi_stop();
        return 0U;
    }
    if (!twi_write_byte(reg_addr)) {
        twi_stop();
        return 0U;
    }
    if (!twi_start((uint8_t)((dev_addr_7bit << 1) | 0x01U))) {
        twi_stop();
        return 0U;
    }
    if (!twi_read_nack(data)) {
        twi_stop();
        return 0U;
    }
    twi_stop();
    return 1U;
}

