/*
 * I2C.c  -  I2C (TWI0) driver, required for MPU6050 data.
 *
 *   Breakout pins : INT   AD0   XCL   XDA   SDA    SCL    GND    VCC
 *   Wire colours  : WHT   -     -     -     GRN    BLU    BLK    RED
 */

#include "config.h"
#include "I2C.h"

#include <avr/io.h>
#include <util/delay.h>
#include <util/twi.h>    
#include <stddef.h>      

// Timeout after ~700us to prevent program stalling if I2C hangs
#define I2C_TIMEOUT_US      700UL
#define I2C_LOOP_CYCLES     5UL		// approx
#define I2C_TIMEOUT_LOOPS   ((I2C_TIMEOUT_US * (F_CPU / 1000000UL)) / I2C_LOOP_CYCLES)

#define I2C_FREQ_HZ         100000UL
/* SCL frequency = F_CPU / (16 + 2 x TWBR x prescaler)
 * With prescaler 1: TWBR = ((F_CPU / f_SCL) - 16) / 2
 * = ((16 000 000 / 100 000) - 16) / 2 = 72. */
#define I2C_TWBR_VALUE      (((F_CPU / I2C_FREQ_HZ) - 16UL) / 2UL)

/* The TWI hardware sets the TWINT flag when the current operation has finished. 
 * This waits but gives up after I2C_TIMEOUT_LOOPS. Returns 1 if TWINT set, 0 on timeout. */
static uint8_t twi_wait_twint(void) {
    uint16_t guard = (uint16_t)I2C_TIMEOUT_LOOPS;
    while (!(TWCR0 & (1 << TWINT))) {
        if (--guard == 0U) {
            return 0U;
        }
    }
    return 1U;
}

/* Sends a START (or repeated START) condition followed by the
 * device address byte (7-bit address shifted left, plus 0 for write or 1 for
 * read), and checks the hardware status codes: TW_START / TW_REP_START =
 * START sent, TW_MT_SLA_ACK = address+write acknowledged, TW_MR_SLA_ACK =
 * address+read acknowledged. TWCR0 is the TWI control register: TWEN enables
 * the hardware, TWSTA requests a START condition, and writing 1 to TWINT
 * clears the flag and starts the operation (the hardware sets it again when
 * done). Returns 1 if everything was acknowledged. */
static uint8_t twi_start_and_address(uint8_t sla_rw) {
    TWCR0 = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    uint8_t status = TWSR0 & TW_STATUS_MASK;
    if ((status != TW_START) && (status != TW_REP_START)) {
        return 0U;
    }

    TWDR0 = sla_rw;
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    status = TWSR0 & TW_STATUS_MASK;
    /* The expected acknowledge depends on the direction bit (bit 0). */
    uint8_t expected = (sla_rw & 0x01U) ? TW_MR_SLA_ACK : TW_MT_SLA_ACK;
    return (status == expected) ? 1U : 0U;
}

/* Sends a STOP condition. The hardware clears TWSTO itself once
 * the STOP has really been sent on the bus; waiting for that (with a
 * timeout) guarantees the next START cannot overlap it. */
static void twi_stop(void) {
    TWCR0 = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t guard = (uint16_t)I2C_TIMEOUT_LOOPS;
    while ((TWCR0 & (1 << TWSTO)) && (--guard != 0U)) {
        /* wait */
    }
}

/* Sends one data byte and returns 1 if the receiver
 * acknowledged it (status TW_MT_DATA_ACK). */
static uint8_t twi_write_byte(uint8_t data) {
    TWDR0 = data;
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    return ((TWSR0 & TW_STATUS_MASK) == TW_MT_DATA_ACK) ? 1U : 0U;
}

/* Receives one byte and answers with ACK (TWEA set)
 * Status TW_MR_DATA_ACK = byte received, ACK returned. */
static uint8_t twi_read_ack(uint8_t *byte) {
    TWCR0 = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
    if (!twi_wait_twint()) {
        return 0U;
    }
    if ((TWSR0 & TW_STATUS_MASK) != TW_MR_DATA_ACK) {
        return 0U;
    }
    *byte = TWDR0;
    return 1U;
}

/* Receives one byte and answers with NACK (TWEA not set). The last
 * wanted byte is NACKed so the device knows to stop sending.
 * Status TW_MR_DATA_NACK = byte received, NACK returned. */
static uint8_t twi_read_nack(uint8_t *byte) {
    TWCR0 = (1 << TWINT) | (1 << TWEN);
    if (!twi_wait_twint()) {
        return 0U;
    }
    if ((TWSR0 & TW_STATUS_MASK) != TW_MR_DATA_NACK) {
        return 0U;
    }
    *byte = TWDR0;
    return 1U;
}

/* Enables the TWI hardware at 100 kHz. TWSR0 = 0 selects
 * prescaler 1, TWBR0 sets the bit-rate divider (see I2C_TWBR_VALUE) and
 * TWCR0 = TWEN switches the peripheral on. */
void i2c0_init_100k(void) {
    // Enables the internal pull-ups on SDA (PC4) and SCL (PC5)
    PORTC |= (1 << PC4) | (1 << PC5);

    TWSR0 = 0x00U;                      // prescaler = 1
    TWBR0 = (uint8_t)I2C_TWBR_VALUE;    // 72 -> 100 kHz at 16 MHz
    TWCR0 = (1 << TWEN);                // enable TWI hardware
}

/* Writes one byte to a device register:
 * START + address(write), register number, data byte, STOP. Returns 1 on
 * success. */
uint8_t i2c0_write_reg(uint8_t dev_addr_7bit, uint8_t reg, uint8_t value) {
    if (!twi_start_and_address((uint8_t)(dev_addr_7bit << 1) | 0U)) {
        goto fail;
    }
    if (!twi_write_byte(reg)) {
        goto fail;
    }
    if (!twi_write_byte(value)) {
        goto fail;
    }
    twi_stop();
    return 1U;

fail:
    twi_stop();
    return 0U;
}

// Reads one register: write the register number, then START and read one byte
uint8_t i2c0_read_reg(uint8_t dev_addr_7bit, uint8_t reg, uint8_t *value) {
    return i2c0_read_bytes(dev_addr_7bit, reg, value, 1U);
}

/* Reads len bytes starting at register start_reg: START + address(write), 
 * send the register number, repeated START + address(read), read len bytes, STOP.
 * Returns 1 on success. The device increments its register pointer after each byte */
uint8_t i2c0_read_bytes(uint8_t dev_addr_7bit, uint8_t start_reg,
                        uint8_t *buf, uint8_t len) {
    uint8_t i;

    if ((buf == NULL) || (len == 0U)) {
        return 0U;
    }
    if (!twi_start_and_address((uint8_t)(dev_addr_7bit << 1) | 0U)) {
        goto fail;
    }
    if (!twi_write_byte(start_reg)) {
        goto fail;
    }
    /* Repeated START, now addressing the device for reading. */
    if (!twi_start_and_address((uint8_t)(dev_addr_7bit << 1) | 1U)) {
        goto fail;
    }
    for (i = 0U; i < len; i++) {
        uint8_t ok = ((uint8_t)(i + 1U) < len) ? twi_read_ack(&buf[i])
                                               : twi_read_nack(&buf[i]);
        if (!ok) {
            goto fail;
        }
    }
    twi_stop();
    return 1U;

fail:
    twi_stop();
    return 0U;
}

/* I2C bus-hang recovery. If the MCU resets (or an error happens)
 * in the middle of a byte, a device can keep holding the data line SDA low and
 * the bus is dead. The standard cure: switch the pins to plain GPIO, clock SCL
 * up to 9 times (a byte is 8 bits plus an ACK bit) so the device can finish
 * shifting out its byte and release SDA, generate a STOP condition, and then
 * re-enable the TWI hardware. PC4 and PC5 are SDA and SCL of TWI0 on the
 * ATmega328PB. This routine knows nothing about any particular device; the
 * caller re-configures the device afterwards. */
void i2c0_bus_recover(void) {
    /* Step 1: switch the TWI hardware off so it releases PC4 (SDA) and
     * PC5 (SCL) and they can be driven as ordinary pins. */
    TWCR0 = 0U;

    /* SDA (PC4) becomes an input with pull-up so we can read whether the
     * device is holding it low; SCL (PC5) becomes an output driven high. */
    DDRC  &= ~(1 << PC4);
    PORTC |=  (1 << PC4) | (1 << PC5);
    DDRC  |=  (1 << PC5);
    _delay_us(10);

    /* Step 2: pulse SCL up to 9 times, stopping as soon as SDA reads high. */
    for (uint8_t i = 0U; i < 9U; i++) {
        if ((PINC & (1 << PC4)) != 0U) {
            break;
        }
        PORTC &= ~(1 << PC5);
        _delay_us(10);
        PORTC |=  (1 << PC5);
        _delay_us(10);
    }

    /* Step 3: generate a clean STOP: pull SDA low, then SCL high, then
     * release SDA high while SCL is high. This tells every device on the
     * bus that the transfer is over. */
    PORTC &= ~(1 << PC4);
    DDRC  |=  (1 << PC4);
    _delay_us(10);
    PORTC |=  (1 << PC5);
    _delay_us(10);
    PORTC |=  (1 << PC4);
    _delay_us(10);

    /* Step 4: release both pins back to inputs with pull-ups, then give
     * control back to the TWI hardware. */
    DDRC  &= ~((1 << PC4) | (1 << PC5));
    PORTC |=  (1 << PC4) | (1 << PC5);
    i2c0_init_100k();
}
