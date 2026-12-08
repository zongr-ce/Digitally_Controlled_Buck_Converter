/**
 * @file    i2c.h
 * @brief   I2C1 bare-metal driver — blocking, master-only, 400 kHz.
 *
 * Hardware
 * --------
 *   PB6 → I2C1_SCL  (AF4, open-drain, 4.7 kΩ external pull-up to 3.3 V)
 *   PB7 → I2C1_SDA  (AF4, open-drain, 4.7 kΩ external pull-up to 3.3 V)
 *
 * I2C1 TIMINGR (400 kHz fast-mode, PRESC=4, SYSCLK=170 MHz)
 * -----------------------------------------------------------
 *   Pre-calculated value: 0x10B17DB4
 *   (PRESC=1, SCLDEL=0xB, SDADEL=0x1, SCLH=0x7D, SCLL=0xB4)
 *   Generated with STM32CubeMX I2C timing tool for 170 MHz / 400 kHz.
 *
 * Usage
 * -----
 *   i2c_init();
 *   uint8_t buf[] = { reg, data };
 *   i2c_write(0x3C, buf, 2);   // write 2 bytes to device at 0x3C
 */

#ifndef I2C_H
#define I2C_H

#include <stdint.h>

/* I2C TIMINGR value pre-calculated for 170 MHz SYSCLK, 400 kHz fast-mode     */
#define I2C1_TIMING_400KHZ   0x10B17DB4UL

/* Return codes */
#define I2C_OK               0
#define I2C_ERR_TIMEOUT     -1
#define I2C_ERR_NACK        -2

/**
 * @brief  Initialise I2C1: GPIO, RCC, TIMINGR, enable peripheral.
 */
void i2c_init(void);

/**
 * @brief  Write len bytes to device at 7-bit address addr.
 * @param  addr  7-bit I2C address (not shifted — driver shifts internally).
 * @param  data  Pointer to byte array to transmit.
 * @param  len   Number of bytes to send.
 * @return I2C_OK on success, I2C_ERR_TIMEOUT or I2C_ERR_NACK on failure.
 */
int i2c_write(uint8_t addr, const uint8_t *data, uint16_t len);

/**
 * @brief  Read len bytes from device at 7-bit address addr into buf.
 * @return I2C_OK on success, negative error code on failure.
 */
int i2c_read(uint8_t addr, uint8_t *buf, uint16_t len);

#endif /* I2C_H */
