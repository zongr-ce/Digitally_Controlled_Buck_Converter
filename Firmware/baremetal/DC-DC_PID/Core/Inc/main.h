/**
 * @file    main.h
 * @brief   System-wide configuration, pin assignments, and shared state.
 *
 * Target:  STM32G431KB @ 170 MHz (Nucleo-G431KB)
 * Toolchain: STM32CubeIDE / arm-none-eabi-gcc
 *
 * Pin map
 * -------
 *  PA0  → ADC1_IN1   Vout sense (resistor divider 8.7k/3.3k, ratio = 0.275)
 *  PA1  → ADC1_IN2   Iout sense (INA180A2 output, gain = 20 V/V)
 *  PA2  → USART2_TX  (AF7) ST-Link virtual COM
 *  PA3  → USART2_RX  (AF7)
 *  PA8  → TIM1_CH1   (AF6)  200 kHz PWM to IR2104 IN
 *  PB4  → SD_EN      GPIO output, push-pull, active-high → IR2104 SD pin
 *  PB6  → I2C1_SCL   (AF4) SSD1306 OLED
 *  PB7  → I2C1_SDA   (AF4)
 */

#ifndef MAIN_H
#define MAIN_H

#include "stm32g4xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ── Clock frequencies ─────────────────────────────────────────────────────── */
#define SYSCLK_HZ        170000000UL   /* PLL → 170 MHz                        */
#define APB1_HZ           85000000UL   /* APB1 prescaler = 2                   */
#define APB2_HZ          170000000UL   /* APB2 prescaler = 1                   */

/* ── PWM / buck converter ──────────────────────────────────────────────────── */
#define PWM_FREQ_HZ          200000UL
/* TIM1_CH1 on PA8 (AF6). TIM1 clock = APB2 = 170 MHz.                        */
/* ARR = 849  →  f = 170 MHz / 850 = 200 kHz                                  */
#define PWM_PERIOD           850UL     /* ticks per cycle (ARR = PWM_PERIOD-1) */
#define DUTY_MIN_PCT         15U
#define DUTY_MAX_PCT         83U
#define DUTY_MIN_TICKS       ((PWM_PERIOD * DUTY_MIN_PCT) / 100U)     /* 127  */
#define DUTY_MAX_TICKS       ((PWM_PERIOD * DUTY_MAX_PCT) / 100U)     /* 705  */

/* ── Voltage / current scaling ─────────────────────────────────────────────── */
#define ADC_FULL_SCALE       4095.0f
#define VREF_V               3.3f

/* Vout sense divider: R_top = 12 kΩ, R_bot = 3.3 kΩ                          */
/* ratio = R_bot / (R_top + R_bot) = 3.3 / 15.3 = 0.275                        */
#define VOUT_DIVIDER_RATIO   0.2157f
/* Vout_actual = (ADC_raw / 4095) * 3.3 / 0.275                              */

/* INA180A2: gain = 50 V/V, Rshunt = 20 mΩ                                    */
/* Vina_out = Iout * Rshunt * gain = Iout * 0.020 * 50 = Iout * 1.0           */
/* Iout = Vina_out / 1.0                                                       */
#define INA180_GAIN          50.0f
#define SHUNT_OHMS           0.020f
#define INA180_SCALE         (INA180_GAIN * SHUNT_OHMS)   /* 1.0 V/A          */

/* Operating limits */
#define VOUT_MIN_V           1.8f
#define VOUT_MAX_V           10.0f
#define IOUT_MAX_A           3.2f      /* fault threshold (10% above rated)    */

/* ── SD_EN GPIO ────────────────────────────────────────────────────────────── */
#define SDEN_GPIO            GPIOB
#define SDEN_PIN             4U
#define SDEN_HIGH()          (SDEN_GPIO->BSRR = (1U << SDEN_PIN))
#define SDEN_LOW()           (SDEN_GPIO->BSRR = (1U << (SDEN_PIN + 16U)))

/* ── PID / control loop ────────────────────────────────────────────────────── */
#define PID_PERIOD_US        100U         /* 100 µs = 10 kHz update rate       */
#define PID_DT_S             (PID_PERIOD_US * 1.0e-6f)

/* Default PID gains (tune during bring-up via UART) */
#define PID_KP_DEFAULT       0.8f
#define PID_KI_DEFAULT       120.0f
#define PID_KD_DEFAULT       0.0002f

/* ── Soft-start ────────────────────────────────────────────────────────────── */
/* Ramps setpoint at 0.5 mV per PID tick = ~1.8 V in 3600 ticks = 360 ms     */
#define SOFTSTART_STEP_V     0.0005f

/* ── OLED refresh ──────────────────────────────────────────────────────────── */
#define OLED_REFRESH_MS      100U

/* ── UART ──────────────────────────────────────────────────────────────────── */
#define UART_BAUD            115200U
#define UART_RX_BUF_LEN      64U

/* ── Shared volatile state (written in ISR, read in main loop) ─────────────── */
extern volatile float  g_vout_v;       /* measured output voltage (V)          */
extern volatile float  g_iout_a;       /* measured output current (A)          */
extern volatile float  g_setpoint_v;   /* target voltage commanded by UART     */
extern volatile bool   g_fault;        /* true = overcurrent / fault condition */

/* ── Utility macros ────────────────────────────────────────────────────────── */
#define CLAMP(x, lo, hi)  ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))
#define ARRAY_LEN(a)       (sizeof(a) / sizeof((a)[0]))

#endif /* MAIN_H */
