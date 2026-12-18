/*
 * I2C.h  - I2C (TWI0) driver
 *
 * I2C is a two-wire bus (SDA = data, SCL = clock). The MCU is
 * the "master": it starts every transfer, addresses a device by its 7-bit
 * address and reads or writes its registers.
 */

#ifndef I2C_H
#define I2C_H

#include <stdint.h>

/* Enables the TWI0 hardware at 100 kHz on PC4 (SDA) / PC5 (SCL). */
void i2c0_init_100k(void);

/* Writes one byte to a device register. dev_addr_7bit is the plain 7-bit
 * address (for example 0x68), not the shifted 8-bit form. */
uint8_t i2c0_write_reg(uint8_t dev_addr_7bit, uint8_t reg, uint8_t value);

/* Reads one byte from a device register into *value. */
uint8_t i2c0_read_reg(uint8_t dev_addr_7bit, uint8_t reg, uint8_t *value);

/* Reads len consecutive registers starting at start_reg into buf. */
uint8_t i2c0_read_bytes(uint8_t dev_addr_7bit, uint8_t start_reg,
                        uint8_t *buf, uint8_t len);

/* Frees a bus that a device is holding low, then re-enables the TWI0  */
void i2c0_bus_recover(void);

#endif /* I2C_H */
