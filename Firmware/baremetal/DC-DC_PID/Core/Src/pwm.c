/**
 * @file    pwm.c
 * @brief   TIM1 CH1 — 200 kHz PWM on PA8 (AF6).
 *
 * NOTE: The STM32G431 does NOT have HRTIM. TIM1 is the advanced-control
 *       timer on APB2 and is the correct peripheral for this application.
 *
 * Register-level walkthrough
 * --------------------------
 * 1. Enable RCC clocks: GPIOA (AHB2), TIM1 (APB2).
 * 2. PA8: AF6 (TIM1_CH1), push-pull, very high speed.
 * 3. TIM1 time base:
 *      PSC = 0        -> timer tick = APB2 = 170 MHz
 *      ARR = 849      -> period = 850 ticks -> f = 170 MHz / 850 = 200 kHz
 * 4. PWM Mode 1 on CH1 (CCMR1): output HIGH while CNT < CCR1.
 *      OC1M  = 110b   -> PWM mode 1
 *      OC1PE = 1      -> CCR1 preload enable
 * 5. CCR1 = initial duty (DUTY_MIN_TICKS = 127).
 * 6. ARPE = 1         -> ARR preload enable.
 * 7. EGR.UG = 1       -> load preload registers immediately.
 * 8. CCER.CC1E = 1    -> enable CH1 output compare.
 * 9. BDTR.MOE = 1     -> Main Output Enable (required for TIM1).
 *10. CR1.CEN = 1      -> start counter.
 *
 * Output starts DISABLED. Call pwm_enable() to assert SD_EN and open output.
 * pwm_disable() clears MOE (immediate break shutdown) then de-asserts SD_EN.
 */

#include "pwm.h"
#include "main.h"

static uint8_t s_enabled = 0;

/* ── Private: SD_EN GPIO (PB4) ─────────────────────────────────────────────── */
static void sden_gpio_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    __DSB();

    GPIOB->MODER  &= ~(3U << (SDEN_PIN * 2U));
    GPIOB->MODER  |=  (1U << (SDEN_PIN * 2U));   /* output mode               */
    GPIOB->OTYPER &= ~(1U << SDEN_PIN);           /* push-pull                 */
    GPIOB->OSPEEDR&= ~(3U << (SDEN_PIN * 2U));    /* low speed sufficient      */
    GPIOB->PUPDR  &= ~(3U << (SDEN_PIN * 2U));    /* no pull                   */

    SDEN_LOW();   /* safe default: gate driver OFF                             */
}

/* ── pwm_init ──────────────────────────────────────────────────────────────── */
void pwm_init(void)
{
    /* 1. Clocks */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    __DSB();

    /* 2. PA8 -> TIM1_CH1, AF6, push-pull, very high speed */
    GPIOA->MODER   &= ~(3U << (8U * 2U));
    GPIOA->MODER   |=  (2U << (8U * 2U));          /* alternate function        */
    GPIOA->OTYPER  &= ~(1U << 8U);                 /* push-pull                 */
    GPIOA->OSPEEDR |=  (3U << (8U * 2U));          /* very high speed           */
    GPIOA->PUPDR   &= ~(3U << (8U * 2U));          /* no pull                   */
    /* AFRH (AFR[1]): pin 8 occupies bits [3:0] */
    GPIOA->AFR[1]  &= ~(0xFU << 0U);
    GPIOA->AFR[1]  |=  (6U   << 0U);               /* AF6 = TIM1_CH1            */

    sden_gpio_init();

    /* 3. Time base: PSC=0, ARR=849 -> 200 kHz */
    TIM1->PSC  = 0U;
    TIM1->ARR  = (uint32_t)(PWM_PERIOD - 1UL);     /* 849                       */

    /* 4. PWM Mode 1 on CH1: OC1M=110b, OC1PE=1 */
    TIM1->CCMR1 &= ~(TIM_CCMR1_OC1M | TIM_CCMR1_OC1PE);
    TIM1->CCMR1 |=  (TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2)  /* 110b           */
                 |   TIM_CCMR1_OC1PE;                         /* preload enable */

    /* 5. Initial duty cycle */
    TIM1->CCR1 = DUTY_MIN_TICKS;

    /* 6. Auto-reload preload enable */
    TIM1->CR1 |= TIM_CR1_ARPE;

    /* 7. Generate update event to load preload registers */
    TIM1->EGR |= TIM_EGR_UG;

    /* 8. CH1 active-high polarity */
    TIM1->CCER &= ~TIM_CCER_CC1P;

    /* 9+10. Start counter — output pin stays inactive until pwm_enable()     */
    TIM1->CR1 |= TIM_CR1_CEN;

    /* CC1E and MOE deliberately left clear — pwm_enable() opens the output   */
    s_enabled = 0;
}

/* ── pwm_set_duty_ticks ────────────────────────────────────────────────────── */
void pwm_set_duty_ticks(uint32_t ticks)
{
    if (ticks < DUTY_MIN_TICKS) ticks = DUTY_MIN_TICKS;
    if (ticks > DUTY_MAX_TICKS) ticks = DUTY_MAX_TICKS;
    TIM1->CCR1 = ticks;
}

/* ── pwm_set_duty_percent ──────────────────────────────────────────────────── */
void pwm_set_duty_percent(float pct)
{
    if (pct < (float)DUTY_MIN_PCT) pct = (float)DUTY_MIN_PCT;
    if (pct > (float)DUTY_MAX_PCT) pct = (float)DUTY_MAX_PCT;
    pwm_set_duty_ticks((uint32_t)(pct * (float)PWM_PERIOD / 100.0f));
}

/* ── pwm_enable ────────────────────────────────────────────────────────────── */
void pwm_enable(void)
{
    /* Assert SD_EN first — gate driver primed before PWM signal appears      */
    SDEN_HIGH();
    TIM1->CCER |= TIM_CCER_CC1E;    /* enable CH1 output                     */
    TIM1->BDTR |= TIM_BDTR_MOE;     /* main output enable — required for TIM1*/
    s_enabled = 1;
}

/* ── pwm_disable ───────────────────────────────────────────────────────────── */
void pwm_disable(void)
{
    /* Clearing MOE is an immediate break — all TIM1 outputs go to idle state */
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->CCER &= ~TIM_CCER_CC1E;
    SDEN_LOW();
    s_enabled = 0;
}

/* ── pwm_is_enabled ────────────────────────────────────────────────────────── */
uint8_t pwm_is_enabled(void)
{
    return s_enabled;
}
