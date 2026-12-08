/**
 * @file    adc.h
 * @brief   ADC1 with DMA — continuous dual-channel scan for Vout and Iout.
 *
 * Channels
 * --------
 *   ADC1_IN1  (PA0) → Vout through resistor divider (12 kΩ / 3.3 kΩ)
 *   ADC1_IN2  (PA1) → INA180A2 output  (Iout × 0.4 V/A)
 *
 * DMA setup
 * ---------
 *   DMA1 Channel 1, circular mode, 2 × uint16_t.
 *   The buffer is updated continuously at ~1 MHz sample rate (ADC clock / 3.5
 *   sample cycles).  The PID ISR reads the latest values directly from the
 *   DMA buffer — no interrupt needed on the ADC side.
 *
 * Conversion formulas
 * -------------------
 *   Vout [V]  = (raw_vout / 4095.0) * 3.3 / 0.275
 *   Iout [A]  = (raw_iout / 4095.0) * 3.3 / 0.4
 */

#ifndef ADC_H
#define ADC_H

#include <stdint.h>

/**
 * @brief  Configure ADC1 + DMA1 for continuous dual-channel scan.
 *         Must be called before the PID loop starts.
 */
void     adc_init(void);

/**
 * @brief  Return the latest raw Vout ADC sample (0–4095).
 */
uint16_t adc_raw_vout(void);

/**
 * @brief  Return the latest raw Iout ADC sample (0–4095).
 */
uint16_t adc_raw_iout(void);

/**
 * @brief  Return Vout converted to volts.
 *         Accounts for the 27k/10k resistor divider (ratio = 0.270).
 */
float    adc_vout_volts(void);

/**
 * @brief  Return Iout converted to amperes.
 *         Accounts for INA180A2 gain (50 V/V) and shunt (20 mΩ).
 */
float    adc_iout_amps(void);

#endif /* ADC_H */
