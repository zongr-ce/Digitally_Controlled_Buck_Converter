/**
 * @file    main.c
 * @brief   Digitally-Controlled Synchronous Buck Converter — main application.
 *
 * System overview
 * ---------------
 *   12 V input → IR2104 half-bridge driver → IRLZ44N × 2 → 47 µH inductor
 *   → output caps → 1.8–10 V / 3 A output.
 *
 *   STM32G431KB (170 MHz) controls the converter:
 *     • TIM1_CH1 (PA8)       → 200 kHz PWM → IR2104 IN
 *     • PB4 (SD_EN)          → IR2104 SD (gate driver enable)
 *     • ADC1_IN1 (PA0)       → Vout sense (27k/10k divider)
 *     • ADC1_IN2 (PA1)       → Iout sense (INA180A2, gain=50)
 *     • USART2 (PA2/PA3)     → 38400 baud command/telemetry
 *     • I2C1 (PB6/PB7)       → SSD1306 OLED display
 *
 * Startup sequence
 * ----------------
 *   1. SystemClock_Config()  — PLL → 170 MHz
 *   2. adc_init()            — ADC + DMA continuous scan starts
 *   3. uart_init()           — USART2 command interface ready
 *   4. i2c_init()            — I2C1 for OLED
 *   5. oled_init()           — SSD1306 splash screen
 *   6. pwm_init()            — HRTIM configured, output DISABLED
 *   7. pid_init()            — PID gains loaded, soft-start armed
 *   8. TIM6_init()           — 100 µs PID ISR armed
 *   9. pwm_enable()          — SD_EN asserted, HRTIM output enabled
 *   10. Main loop            — UART commands, OLED refresh, telemetry
 *
 * PID ISR (TIM6_DAC_IRQHandler, 10 kHz)
 * ----------------------------------------
 *   Read ADC → soft-start tick → pid_update() → pwm_set_duty_ticks()
 *   Overcurrent check → fault latch → pwm_disable()
 *
 * Fault handling
 * --------------
 *   If Iout > IOUT_MAX_A: g_fault = true, PWM disabled immediately.
 *   Recovery: send "START\n" over UART (clears fault, resets PID, restarts PWM).
 */

#include <stdint.h> 
#include <stdbool.h>
#include "main.h"
#include "pid.h"
#include "pwm.h"
#include "adc.h"
#include "uart.h"
#include "i2c.h"
#include "oled.h"

/* ── Shared volatile state ─────────────────────────────────────────────────── */
volatile float  g_vout_v     = 0.0f;
volatile float  g_iout_a     = 0.0f;
volatile float  g_setpoint_v = 5.0f;   /* default 5 V at startup              */
volatile bool   g_fault      = false;

/* ── PID instance (extern'd in uart.c) ────────────────────────────────────── */
PID_t g_pid;

/* ── Simple ms tick counter (incremented in SysTick_Handler) ──────────────── */
static volatile uint32_t s_tick_ms = 0;

/* ── Private prototypes ────────────────────────────────────────────────────── */
static void SystemClock_Config(void);
static void TIM6_Init(void);
static void delay_ms(uint32_t ms);

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  main                                                                       */
/* ═══════════════════════════════════════════════════════════════════════════ */
int main(void)
{
    /* Configure system clock: HSI16 → PLL → 170 MHz                         */
    SystemClock_Config();

    /* SysTick at 1 kHz for delay_ms()                                        */
    SysTick_Config(SYSCLK_HZ / 1000U);

    /* Peripheral init */
    adc_init();      /* ADC1 + DMA — continuous scan starts immediately       */
    uart_init();     /* USART2 38400 baud                                      */
    i2c_init();      /* I2C1 400 kHz for OLED                                 */
    oled_init();     /* SSD1306 init + clear screen                           */
    pwm_init();      /* HRTIM configured, output disabled                     */

    /* PID: gains, output limits in HRTIM ticks                               */
    pid_init(&g_pid,
             PID_KP_DEFAULT,
             PID_KI_DEFAULT,
             PID_KD_DEFAULT,
             (float)DUTY_MIN_TICKS,
             (float)DUTY_MAX_TICKS);

    /* 100 µs PID timer */
    TIM6_Init();

    /* Splash screen */
    oled_print_status(0.0f, 0.0f, g_setpoint_v, false);
    uart_send_str("\r\nBuck Converter Firmware v1.0\r\n");
    uart_send_str("Commands: V=<v> P=<kp> I=<ki> D=<kd> STATUS STOP START\r\n");

    delay_ms(500);   /* let ADC DMA buffer fill                                */

    /* Enable PWM — from this point the converter is live */
    pwm_enable();

    /* ── Main loop ─────────────────────────────────────────────────────────── */
    uint32_t last_telem_ms = 0;
    uint32_t last_oled_ms  = 0;

    while (1)
    {
        /* 1. Process incoming UART commands (non-blocking) */
        uart_poll_command();

        /* 2. Telemetry every 500 ms */
        if ((s_tick_ms - last_telem_ms) >= 500U) {
            last_telem_ms = s_tick_ms;
            float duty_pct = (float)TIM1->CCR1 * 100.0f / (float)PWM_PERIOD;
            uart_send_telemetry(g_vout_v, g_iout_a, g_setpoint_v, duty_pct);
        }

        /* 3. OLED refresh every OLED_REFRESH_MS */
        if ((s_tick_ms - last_oled_ms) >= OLED_REFRESH_MS) {
            last_oled_ms = s_tick_ms;
            oled_print_status(g_vout_v, g_iout_a, g_setpoint_v, g_fault);
        }

        /* 4. Fault annunciation */
        if (g_fault && pwm_is_enabled()) {
            /* Should already be disabled by ISR, but belt-and-suspenders      */
            pwm_disable();
            uart_send_str("FAULT: overcurrent — send START to recover\r\n");
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  TIM6 ISR — PID control loop at 10 kHz (100 µs)                            */
/* ═══════════════════════════════════════════════════════════════════════════ */
void TIM6_DAC_IRQHandler(void)
{
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR &= ~TIM_SR_UIF;   /* clear update interrupt flag             */

        /* Skip if fault is latched */
        if (g_fault) return;

        /* 1. Read ADC with exponential moving average filter (α=0.1, τ≈1 ms)  */
        /*    Attenuates single-sample switching noise by 10× per glitch tick. */
        static float vout_filt = 0.0f;
        static float iout_filt = 0.0f;
        vout_filt = 0.9f * vout_filt + 0.1f * adc_vout_volts();
        iout_filt = 0.9f * iout_filt + 0.1f * adc_iout_amps();
        float vout = vout_filt;
        float iout = iout_filt;

        /* 2. Overcurrent protection */
        if (iout > IOUT_MAX_A) {
            g_fault = true;
            pwm_disable();           /* immediate shutdown                     */
            g_vout_v = vout;
            g_iout_a = iout;
            return;
        }

        /* 3. Soft-start: ramp setpoint from 0 V to g_setpoint_v */
        float sp = pid_softstart_tick(&g_pid, g_setpoint_v, SOFTSTART_STEP_V);

        /* 4. PID compute → duty cycle in HRTIM ticks */
        float duty = pid_update(&g_pid, sp, vout, PID_DT_S);
        pwm_set_duty_ticks((uint32_t)duty);

        /* 5. Update shared state for main loop / telemetry */
        g_vout_v = vout;
        g_iout_a = iout;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  USART2 IRQ — forwards to uart driver                                       */
/* ═══════════════════════════════════════════════════════════════════════════ */
void USART2_IRQHandler(void)
{
    uart_irq_handler();
}

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  SysTick — 1 ms tick for delay_ms()                                         */
/* ═══════════════════════════════════════════════════════════════════════════ */
void SysTick_Handler(void)
{
    s_tick_ms++;
}

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  SystemClock_Config — HSI16 → PLL → SYSCLK = 170 MHz                       */
/*                                                                             */
/*  PLL configuration:                                                         */
/*    VCO input  = HSI16 / PLLM = 16 / 4 = 4 MHz                              */
/*    VCO output = 4 × PLLN    = 4 × 85 = 340 MHz                             */
/*    PLLRCLK    = 340 / PLLR  = 340 / 2 = 170 MHz → SYSCLK                   */
/*                                                                             */
/*  Flash latency: 8 WS required at 170 MHz in Vcore range 1 boost mode.      */
/* ═══════════════════════════════════════════════════════════════════════════ */
static void SystemClock_Config(void)
{
    /* Enable HSI16 oscillator */
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));

    /* Enable Vcore boost mode (required for 170 MHz on STM32G4) */
    /* Set Vcore range 1 boost in PWR_CR5 */
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    __DSB();
    PWR->CR5 &= ~PWR_CR5_R1MODE;   /* 0 = boost mode enabled                 */

    /* Flash: 8 wait states + instruction cache + prefetch */
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY)
               | FLASH_ACR_LATENCY_8WS
               | FLASH_ACR_ICEN
               | FLASH_ACR_PRFTEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_8WS);

    /* Configure PLL: source = HSI16, PLLM=4, PLLN=85, PLLR=2 */
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI             /* HSI16 source       */
                 | (3U   << RCC_PLLCFGR_PLLM_Pos)      /* PLLM = /4 (field = divider-1 = 3) */
                 | (85U  << RCC_PLLCFGR_PLLN_Pos)      /* PLLN = ×85         */
                 | (0U   << RCC_PLLCFGR_PLLR_Pos)      /* PLLR = /2 (00b)    */
                 | RCC_PLLCFGR_PLLREN;                  /* enable R output    */

    /* Enable PLL */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY));

    /* Set AHB, APB1, APB2 prescalers */
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1    /* AHB  = SYSCLK / 1 = 170 MHz       */
              |  RCC_CFGR_PPRE1_DIV2   /* APB1 = AHB / 2    =  85 MHz       */
              |  RCC_CFGR_PPRE2_DIV1;  /* APB2 = AHB / 1    = 170 MHz       */

    /* Switch system clock to PLL */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);

    /* Update SystemCoreClock (optional — used by SysTick_Config)            */
    SystemCoreClock = SYSCLK_HZ;
}

/* ═══════════════════════════════════════════════════════════════════════════ */
/*  TIM6_Init — basic timer, 100 µs overflow → PID ISR                        */
/*                                                                             */
/*  TIM6 clock = APB1 timer clock = 170 MHz (×2 if APB1 prescaler ≥ 2)       */
/*  PSC = 169  → timer tick = 170 MHz / 170 = 1 MHz                           */
/*  ARR = 99   → period = 100 ticks = 100 µs = 10 kHz                         */
/* ═══════════════════════════════════════════════════════════════════════════ */
static void TIM6_Init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM6EN;
    __DSB();

    TIM6->PSC  = 169U;    /* prescaler: 170 MHz / 170 = 1 MHz                 */
    TIM6->ARR  = 99U;     /* auto-reload: 1 MHz / 100 = 10 kHz (100 µs)      */
    TIM6->DIER |= TIM_DIER_UIE;   /* enable update interrupt                  */
    TIM6->CR1  |= TIM_CR1_CEN;    /* start counter                            */

    NVIC_SetPriority(TIM6_DAC_IRQn, 2);   /* higher priority than UART (5)    */
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

/* ── delay_ms ──────────────────────────────────────────────────────────────── */
static void delay_ms(uint32_t ms)
{
    uint32_t start = s_tick_ms;
    while ((s_tick_ms - start) < ms);
}
