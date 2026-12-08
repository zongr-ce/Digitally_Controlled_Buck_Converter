/**
 * @file    i2c.c
 * @brief   I2C1 bare-metal driver — 400 kHz fast-mode, blocking, master-only.
 *
 * Register-level walkthrough
 * --------------------------
 * 1. Enable GPIOB and I2C1 clocks.
 * 2. PB6 = I2C1_SCL (AF4), PB7 = I2C1_SDA (AF4): open-drain, no pull
 *    (external 4.7 kΩ pull-ups to 3.3 V required on PCB).
 * 3. Disable I2C1 (PE=0) before writing TIMINGR.
 * 4. Write pre-calculated TIMINGR for 400 kHz at 170 MHz SYSCLK.
 * 5. Enable I2C1 (PE=1).
 *
 * i2c_write() sequence (STM32G4 autoend mode)
 * -------------------------------------------
 *   CR2 ← SADD | NBYTES | AUTOEND | START
 *   For each byte: wait TXIS, write TDR
 *   Wait STOPF (auto-generated), clear STOPF
 *
 * TIMINGR value 0x10B17DB4 breakdown (from CubeMX, 170 MHz, 400 kHz):
 *   PRESC  = 1  (bits 31:28)
 *   SCLDEL = 0xB (bits 23:20)  — SCL delay
 *   SDADEL = 0x1 (bits 19:16)  — SDA delay
 *   SCLH   = 0x7D (bits 15:8)  — SCL high time
 *   SCLL   = 0xB4 (bits 7:0)   — SCL low time
 */

#include "i2c.h"
#include "main.h"

#define I2C_TIMEOUT   50000U   /* loop iterations before timeout               */

/* ── i2c_init ──────────────────────────────────────────────────────────────── */
void i2c_init(void)
{
    /* 1. Clocks */
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
    __DSB();

    /* Select SYSCLK as I2C1 clock source (CCIPR register)                   */
    RCC->CCIPR &= ~RCC_CCIPR_I2C1SEL;
    RCC->CCIPR |=  (1U << RCC_CCIPR_I2C1SEL_Pos);  /* 01 = SYSCLK           */

    /* 2. PB6 = SCL (AF4), PB7 = SDA (AF4)                                   */
    /* Both: AF mode, open-drain, no pull (external pull-ups on PCB)          */
    GPIOB->MODER  &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOB->MODER  |=   (2U << (6U * 2U)) | (2U << (7U * 2U));  /* AF        */
    GPIOB->OTYPER |=   (1U << 6U) | (1U << 7U);                 /* open-drain*/
    GPIOB->OSPEEDR|=   (2U << (6U * 2U)) | (2U << (7U * 2U));  /* high spd  */
    GPIOB->PUPDR  &= ~((3U << (6U * 2U)) | (3U << (7U * 2U))); /* no pull   */

    /* AFR[0] = AFRL (pins 0-7): PB6 bits [27:24], PB7 bits [31:28]          */
    GPIOB->AFR[0] &= ~((0xFU << (6U * 4U)) | (0xFU << (7U * 4U)));
    GPIOB->AFR[0] |=   (4U   << (6U * 4U)) | (4U   << (7U * 4U));  /* AF4  */

    /* 3. Disable I2C1 before writing timing */
    I2C1->CR1 &= ~I2C_CR1_PE;

    /* 4. TIMINGR for 400 kHz at 170 MHz SYSCLK */
    I2C1->TIMINGR = I2C1_TIMING_400KHZ;

    /* 5. Enable I2C1 */
    I2C1->CR1 |= I2C_CR1_PE;
}

/* ── i2c_write ─────────────────────────────────────────────────────────────── */
/*                                                                              */
/* Handles transfers of any length by using RELOAD mode for payloads > 255     */
/* bytes (the NBYTES field is only 8 bits wide).  Each 255-byte chunk is sent  */
/* with RELOAD set; the hardware stretches SCL and raises TCR at the end of    */
/* each chunk so the driver can load the next NBYTES value.  The final chunk   */
/* uses AUTOEND to trigger the STOP condition automatically.                   */
/*                                                                              */
/* Example: 1025-byte OLED framebuffer → 4 × 255-byte chunks + 1 × 5-byte    */
/* chunk, all within a single I2C transaction (no repeated START).             */
int i2c_write(uint8_t addr, const uint8_t *data, uint16_t len)
{
    uint32_t timeout;
    uint16_t remaining = len;

    /* Wait until bus is free */
    timeout = I2C_TIMEOUT;
    while ((I2C1->ISR & I2C_ISR_BUSY) && --timeout);
    if (!timeout) return I2C_ERR_TIMEOUT;

    /* First chunk — issue START with address                                  */
    uint8_t chunk = (remaining > 255U) ? 255U : (uint8_t)remaining;
    bool    last  = ((uint16_t)chunk == remaining);

    I2C1->CR2 = ((uint32_t)(addr & 0x7FU) << 1U)     /* SADD (7-bit, shifted)*/
              | ((uint32_t)chunk << I2C_CR2_NBYTES_Pos)
              | (last ? I2C_CR2_AUTOEND : I2C_CR2_RELOAD)
              | I2C_CR2_START;

    for (;;) {
        /* Transmit all bytes in the current chunk */
        for (uint8_t i = 0U; i < chunk; i++) {
            timeout = I2C_TIMEOUT;
            while (!(I2C1->ISR & (I2C_ISR_TXIS | I2C_ISR_NACKF)) && --timeout);
            if (!timeout)                   return I2C_ERR_TIMEOUT;
            if (I2C1->ISR & I2C_ISR_NACKF) {
                I2C1->ICR |= I2C_ICR_NACKCF;
                return I2C_ERR_NACK;
            }
            I2C1->TXDR = *data++;
        }

        remaining = (uint16_t)(remaining - chunk);
        if (remaining == 0U) break;

        /* Wait for TCR — hardware stretches SCL until we reload NBYTES        */
        timeout = I2C_TIMEOUT;
        while (!(I2C1->ISR & I2C_ISR_TCR) && --timeout);
        if (!timeout) return I2C_ERR_TIMEOUT;

        /* Load next chunk — update NBYTES and end-condition bits only,        */
        /* no new START (that would generate a repeated-start condition).      */
        chunk = (remaining > 255U) ? 255U : (uint8_t)remaining;
        last  = ((uint16_t)chunk == remaining);
        I2C1->CR2 = (I2C1->CR2
                     & ~(I2C_CR2_NBYTES | I2C_CR2_RELOAD | I2C_CR2_AUTOEND))
                  | ((uint32_t)chunk << I2C_CR2_NBYTES_Pos)
                  | (last ? I2C_CR2_AUTOEND : I2C_CR2_RELOAD);
    }

    /* Wait for STOP (auto-generated by AUTOEND on the last chunk)            */
    timeout = I2C_TIMEOUT;
    while (!(I2C1->ISR & I2C_ISR_STOPF) && --timeout);
    if (!timeout) return I2C_ERR_TIMEOUT;

    I2C1->ICR |= I2C_ICR_STOPCF;   /* clear STOPF flag                      */
    I2C1->CR2  = 0;                 /* reset CR2                             */

    return I2C_OK;
}

/* ── i2c_read ──────────────────────────────────────────────────────────────── */
int i2c_read(uint8_t addr, uint8_t *buf, uint16_t len)
{
    uint32_t timeout;

    timeout = I2C_TIMEOUT;
    while ((I2C1->ISR & I2C_ISR_BUSY) && --timeout);
    if (!timeout) return I2C_ERR_TIMEOUT;

    /* READ transfer: set RD_WRN bit */
    I2C1->CR2 = ((uint32_t)(addr & 0x7FU) << 1U)
              | ((uint32_t)(len  & 0xFFU) << I2C_CR2_NBYTES_Pos)
              | I2C_CR2_RD_WRN
              | I2C_CR2_AUTOEND
              | I2C_CR2_START;

    for (uint16_t i = 0; i < len; i++) {
        timeout = I2C_TIMEOUT;
        while (!(I2C1->ISR & I2C_ISR_RXNE) && --timeout);
        if (!timeout) return I2C_ERR_TIMEOUT;
        buf[i] = (uint8_t)(I2C1->RXDR & 0xFFU);
    }

    timeout = I2C_TIMEOUT;
    while (!(I2C1->ISR & I2C_ISR_STOPF) && --timeout);
    I2C1->ICR |= I2C_ICR_STOPCF;
    I2C1->CR2  = 0;

    return I2C_OK;
}
