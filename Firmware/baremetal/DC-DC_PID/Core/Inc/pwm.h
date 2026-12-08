/**
 * @file    pwm.h
 * @brief   TIM1 Timer A — 200 kHz PWM on PA8 (TIM1_CHA1, AF13).
 *
 * Hardware path
 * -------------
 *   STM32 PA8 ──[TIM1_CHA1]──► IR2104 IN pin
 *   STM32 PB4 ──[SD_EN GPIO]──► IR2104 SD pin (active-high enable)
 *
 * TIM1 configuration
 * -------------------
 *   Clock source : SYSCLK = 170 MHz (no DLL multiplier)
 *   Period       : TIM1_PERIOD = 850 ticks  →  f = 170 MHz / 850 = 200 kHz
 *   Output 1 set : on period/counter-reset event (start of cycle)
 *   Output 1 rst : on CMP1 match (end of on-time)
 *   Duty cycle   : CMP1 ∈ [DUTY_MIN_TICKS=127, DUTY_MAX_TICKS=705]
 *                  corresponding to 15 %–83 % duty cycle
 *
 * The IR2104 generates complementary HO/LO with internal 500 ns dead time
 * from the single IN signal, so no complementary output is needed here.
 */

#ifndef PWM_H
#define PWM_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  Configure TIM1 Timer A for 200 kHz single-edge PWM on PA8.
 *         Output starts DISABLED (SD_EN is not driven here — use pwm_enable()).
 */
void pwm_init(void);

/**
 * @brief  Set the duty cycle in raw TIM ticks.
 *         Input is clamped to [DUTY_MIN_TICKS, DUTY_MAX_TICKS] internally.
 * @param  ticks  Compare value.  0 = 0 % (never use), 850 = 100 % (never use).
 */
void pwm_set_duty_ticks(uint32_t ticks);

/**
 * @brief  Set the duty cycle as a percentage (0.0–100.0).
 *         Internally clamped to 15–83 %.
 * @param  pct  Duty cycle in percent.
 */
void pwm_set_duty_percent(float pct);

/**
 * @brief  Enable PWM output and assert SD_EN (PB4 high) → IR2104 active.
 *         Call only after init and after ADC/PID are ready.
 */
void pwm_enable(void);

/**
 * @brief  Disable PWM output and de-assert SD_EN (PB4 low) → IR2104 off.
 *         Safe to call from ISR.
 */
void pwm_disable(void);

/**
 * @brief  Return true if the PWM output is currently enabled.
 */
uint8_t pwm_is_enabled(void);

#endif /* PWM_H */
