/**
 * @file    adc.c
 * @brief   ADC1 + DMA1 Ch1 — continuous dual-channel scan, no interrupt needed.
 *
 * Register-level walkthrough
 * --------------------------
 * 1. Enable clocks: GPIOA, DMA1, DMAMUX1, ADC12 (shared clock for ADC1/2).
 * 2. Configure PA0 and PA1 as analog input (MODER = 11b, no pull).
 * 3. DMA1 Ch1: circular, peripheral→memory, 16-bit, 2 words.
 *    DMAMUX1 Ch0 request = ADC1 (request ID 5 on STM32G4).
 * 4. ADC clock: use synchronous HCLK/4 (CKMODE = 01b in ADC12_CCR).
 *    fADC = 170 MHz / 4 = 42.5 MHz → within spec (max 60 MHz).
 * 5. Calibrate ADC (single-ended, required after power-on).
 * 6. Configure scan sequence: SQ1=CH1 (PA0), SQ2=CH2 (PA1), SQR1.L=1 (2 conv).
 * 7. Sample time: 47.5 cycles on both channels (SMPR1 bits).
 * 8. Enable DMA in ADC CR (DMAEN, DMACFG=1 for circular).
 * 9. Enable ADC, start continuous conversion (CONT=1, ADSTART).
 *
 * The DMA buffer adc_buf[2] is updated at ~850 kHz (42.5 MHz / 50 cycles).
 * The PID ISR reads it directly — no ADC interrupt required.
 */

 
#include "adc.h"
#include "main.h"

/* ── DMA buffer (written by DMA, read by application) ─────────────────────── */
static volatile uint16_t adc_buf[2];   /* [0] = Vout (CH1/PA0)                */
                                        /* [1] = Iout (CH2/PA1)                */

/* Timeout for calibration / enable steps */
#define ADC_TIMEOUT_CYCLES   100000U

/* ── adc_init ──────────────────────────────────────────────────────────────── */
void adc_init(void)
{
    uint32_t timeout;

    /* 1a. GPIO clock + PA0/PA1 → analog */
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    __DSB();
    GPIOA->MODER |= (3U << (0U * 2U)) | (3U << (1U * 2U));  /* analog mode  */
    GPIOA->PUPDR &= ~((3U << (0U * 2U)) | (3U << (1U * 2U))); /* no pull    */

    /* 1b. DMA1 + DMAMUX clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    __DSB();

    /* 1c. ADC12 clock */
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN;
    __DSB();

    /* 2. DMAMUX1 Channel 0: ADC1 request (ID = 5 on STM32G4)                */
    DMAMUX1_Channel0->CCR = 5U;   /* ADC1 DMA request                        */

    /* 3. DMA1 Channel 1 configuration                                        */
    DMA1_Channel1->CCR = 0;       /* reset                                    */
    DMA1_Channel1->CMAR  = (uint32_t)adc_buf;
    DMA1_Channel1->CPAR  = (uint32_t)(&ADC1->DR);
    DMA1_Channel1->CNDTR = 2U;    /* 2 transfers (Vout + Iout)                */
    DMA1_Channel1->CCR   =
        DMA_CCR_CIRC    |         /* circular mode                            */
        DMA_CCR_MINC    |         /* memory address increment                 */
        DMA_CCR_PSIZE_0 |         /* peripheral data size = 16 bit            */
        DMA_CCR_MSIZE_0 |         /* memory data size = 16 bit                */
        DMA_CCR_EN;               /* enable channel                           */

    /* 4. ADC clock: synchronous HCLK/4 (CKMODE=11b in ADC12_CCR)            */
    /*    HCLK = 170 MHz → ADC clock = 170/4 = 42.5 MHz (max 60 MHz)        */
    /*    PRESC is ignored in synchronous mode — do not set it.              */
    ADC12_COMMON->CCR &= ~ADC_CCR_CKMODE;
    ADC12_COMMON->CCR |=  ADC_CCR_CKMODE_0 | ADC_CCR_CKMODE_1;  /* HCLK/4 = 42.5 MHz */

    /* Exit deep power-down, enable internal voltage regulator                */
    ADC1->CR &= ~ADC_CR_DEEPPWD;
    ADC1->CR |=  ADC_CR_ADVREGEN;
    /* Wait ≥ 20 µs for regulator startup (at 170 MHz ≈ 3400 cycles)         */
    for (volatile uint32_t i = 5000; i; i--) __NOP();

    /* 5. Calibrate ADC (single-ended mode, ADCALDIF = 0)                    */
    ADC1->CR &= ~ADC_CR_ADCALDIF;
    ADC1->CR |=  ADC_CR_ADCAL;
    timeout = ADC_TIMEOUT_CYCLES;
    while ((ADC1->CR & ADC_CR_ADCAL) && --timeout);

    /* 6. Scan sequence: L=1 (2 conversions), SQ1=CH1, SQ2=CH2               */
    ADC1->SQR1 = (1U  << ADC_SQR1_L_Pos)    |   /* 2 conversions (L = 1)    */
                 (1U  << ADC_SQR1_SQ1_Pos)  |   /* SQ1 = channel 1 (PA0)    */
                 (2U  << ADC_SQR1_SQ2_Pos);      /* SQ2 = channel 2 (PA1)    */

    /* 7. Sample time = 92.5 cycles for CH1 and CH2 (SMP field = 6 = 110b)   */
    /*    At 42.5 MHz: 92.5 / 42.5e6 = 2.18 µs — better noise rejection.   */
    ADC1->SMPR1 = (6U << ADC_SMPR1_SMP1_Pos) |  /* CH1: 92.5 cycles         */
                  (6U << ADC_SMPR1_SMP2_Pos);    /* CH2: 92.5 cycles         */

    /* 8. Enable DMA circular mode and start DMA                              */
    ADC1->CFGR |= ADC_CFGR_DMAEN | ADC_CFGR_DMACFG | ADC_CFGR_CONT;

    /* 9. Enable ADC */
    ADC1->CR |= ADC_CR_ADEN;
    timeout = ADC_TIMEOUT_CYCLES;
    while (!(ADC1->ISR & ADC_ISR_ADRDY) && --timeout);

    /* Start continuous conversion */
    ADC1->CR |= ADC_CR_ADSTART;
}

/* ── Raw accessors ─────────────────────────────────────────────────────────── */
uint16_t adc_raw_vout(void) { return adc_buf[0]; }
uint16_t adc_raw_iout(void) { return adc_buf[1]; }

/* ── Converted values ──────────────────────────────────────────────────────── */
float adc_vout_volts(void)
{
    /* Vout = (raw / 4095) * 3.3 / divider_ratio                             */
    return ((float)adc_buf[0] / ADC_FULL_SCALE) * VREF_V / VOUT_DIVIDER_RATIO;
}

float adc_iout_amps(void)
{
    /* INA180 output = Iout * Rshunt * gain → Iout = Vout_ina / (Rshunt*gain)*/
    float v_ina = ((float)adc_buf[1] / ADC_FULL_SCALE) * VREF_V;
    return v_ina / INA180_SCALE;
}
