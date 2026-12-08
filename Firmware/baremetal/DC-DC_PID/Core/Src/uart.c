/**
 * @file    uart.c
 * @brief   USART2 driver — 115200 8N1, RX ring buffer, polling TX.
 *
 * Register-level walkthrough
 * --------------------------
 * 1. Enable GPIOA and USART2 clocks (USART2 is on APB1).
 * 2. Configure PA2 (TX) and PA3 (RX) as AF7.
 * 3. Set BRR: BRR = fAPB1 / baud = 85 000 000 / 115200 ≈ 738.
 * 4. Enable RXNEIE (RX not empty interrupt) → NVIC.
 * 5. Enable TE + RE + UE in CR1.
 *
 * Command parsing
 * ---------------
 * uart_irq_handler() is called from USART2_IRQHandler (in main.c / it.c).
 * It stores each received byte into a 64-byte ring buffer.
 * uart_poll_command() scans the ring buffer for a complete '\n'-terminated
 * line and dispatches the appropriate action (setpoint, gain change, etc.).
 */

#include "uart.h"
#include "main.h"
#include "pid.h"
#include "pwm.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ── Ring buffer ───────────────────────────────────────────────────────────── */
static volatile uint8_t  rx_buf[UART_RX_BUF_LEN];
static volatile uint8_t  rx_head = 0;   /* written by ISR  */
static volatile uint8_t  rx_tail = 0;   /* read by poll    */

/* ── External PID handle (defined in main.c) ───────────────────────────────── */
extern PID_t g_pid;

/* BRR for 115200 baud at APB1 = 85 MHz                                        */
#define USART2_BRR_VAL   (APB1_HZ / UART_BAUD)   /* 85 000 000 / 115 200 = 738 */

/* ── uart_init ─────────────────────────────────────────────────────────────── */
void uart_init(void)
{
    /* 1. Clocks */
    RCC->AHB2ENR  |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    __DSB();

    /* 2. PA2 → TX (AF7), PA3 → RX (AF7): alternate function, push-pull       */
    /* PA2 */
    GPIOA->MODER  &= ~(3U << (2U * 2U));
    GPIOA->MODER  |=  (2U << (2U * 2U));   /* AF mode                        */
    GPIOA->OTYPER &= ~(1U << 2U);           /* push-pull                      */
    GPIOA->OSPEEDR|=  (2U << (2U * 2U));   /* high speed                     */
    GPIOA->AFR[0] &= ~(0xFU << (2U * 4U));
    GPIOA->AFR[0] |=  (7U   << (2U * 4U)); /* AF7                            */

    /* PA3 */
    GPIOA->MODER  &= ~(3U << (3U * 2U));
    GPIOA->MODER  |=  (2U << (3U * 2U));
    GPIOA->OTYPER &= ~(1U << 3U);
    GPIOA->OSPEEDR|=  (2U << (3U * 2U));
    GPIOA->AFR[0] &= ~(0xFU << (3U * 4U));
    GPIOA->AFR[0] |=  (7U   << (3U * 4U));

    /* 3. Baud rate */
    USART2->BRR = USART2_BRR_VAL;

    /* 4. Enable RX interrupt */
    USART2->CR1 |= USART_CR1_RXNEIE_RXFNEIE;
    NVIC_SetPriority(USART2_IRQn, 5);
    NVIC_EnableIRQ(USART2_IRQn);

    /* 5. Enable USART: TE + RE + UE */
    USART2->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

/* ── uart_send_str ─────────────────────────────────────────────────────────── */
void uart_send_str(const char *s)
{
    while (*s) {
        /* Wait for TX register empty */
        while (!(USART2->ISR & USART_ISR_TXE_TXFNF));
        USART2->TDR = (uint8_t)*s++;
    }
    /* Wait for transmission complete */
    while (!(USART2->ISR & USART_ISR_TC));
}

/* ── uart_send_float ───────────────────────────────────────────────────────── */
void uart_send_float(const char *label, float val)
{
    char buf[32];
    /* Format: "LABEL=x.xx\r\n" */
    int whole = (int)val;
    int frac  = (int)((val - (float)whole) * 100.0f);
    if (frac < 0) frac = -frac;
    snprintf(buf, sizeof(buf), "%s=%d.%02d\r\n", label, whole, frac);
    uart_send_str(buf);
}

/* ── uart_send_telemetry ───────────────────────────────────────────────────── */
void uart_send_telemetry(float vout, float iout, float setpoint, float duty_pct)
{
    char buf[80];
    /* Integer + 2 decimal places for each value */
    snprintf(buf, sizeof(buf),
        "VOUT=%d.%02d IOUT=%d.%02d SP=%d.%02d DUTY=%d.%01d\r\n",
        (int)vout,     (int)((vout     - (int)vout)     * 100),
        (int)iout,     (int)((iout     - (int)iout)     * 100),
        (int)setpoint, (int)((setpoint - (int)setpoint) * 100),
        (int)duty_pct, (int)((duty_pct - (int)duty_pct) * 10));
    uart_send_str(buf);
}

/* ── uart_irq_handler ──────────────────────────────────────────────────────── */
/* Called from USART2_IRQHandler() in main.c                                   */
void uart_irq_handler(void)
{
    if (USART2->ISR & USART_ISR_RXNE_RXFNE) {
        uint8_t byte = (uint8_t)(USART2->RDR & 0xFFU);
        uint8_t next_head = (rx_head + 1U) % UART_RX_BUF_LEN;
        if (next_head != rx_tail) {   /* buffer not full                      */
            rx_buf[rx_head] = byte;
            rx_head = next_head;
        }
    }
}

/* ── uart_poll_command ─────────────────────────────────────────────────────── */
bool uart_poll_command(void)
{
    /* Find a newline in the ring buffer */
    uint8_t tail = rx_tail;
    uint8_t scan = tail;
    bool found = false;
    uint8_t len = 0;

    while (scan != rx_head) {
        if (rx_buf[scan] == '\n' || rx_buf[scan] == '\r') {
            found = true;
            break;
        }
        scan = (scan + 1U) % UART_RX_BUF_LEN;
        len++;
        if (len >= UART_RX_BUF_LEN) break;
    }

    if (!found) return false;
    if (len == 0) {
        /* Lone CR or LF (e.g. the \n after a \r\n pair) — discard and move on */
        rx_tail = (scan + 1U) % UART_RX_BUF_LEN;
        return false;
    }

    /* Copy command into a local buffer */
    char cmd[UART_RX_BUF_LEN];
    for (uint8_t i = 0; i < len; i++) {
        cmd[i] = (char)rx_buf[(tail + i) % UART_RX_BUF_LEN];
    }
    cmd[len] = '\0';

    /* Advance tail past the newline character */
    rx_tail = (scan + 1U) % UART_RX_BUF_LEN;

    /* ── Parse command ─────────────────────────────────────────────────── */
    if (cmd[0] == 'V' && cmd[1] == '=') {
        /* V=<value>  — set output voltage setpoint */
        float v = (float)atof(&cmd[2]);
        if (v >= VOUT_MIN_V && v <= VOUT_MAX_V) {
            g_setpoint_v = v;
            pid_reset(&g_pid);   /* restart soft-start for new setpoint       */
            uart_send_str("OK: setpoint updated\r\n");
        } else {
            uart_send_str("ERR: voltage out of range (1.8-10.0 V)\r\n");
        }
    }
    else if (cmd[0] == 'P' && cmd[1] == '=') {
        g_pid.kp = (float)atof(&cmd[2]);
        uart_send_str("OK: Kp updated\r\n");
    }
    else if (cmd[0] == 'I' && cmd[1] == '=') {
        g_pid.ki = (float)atof(&cmd[2]);
        g_pid.integral = 0.0f;
        uart_send_str("OK: Ki updated\r\n");
    }
    else if (cmd[0] == 'D' && cmd[1] == '=') {
        g_pid.kd = (float)atof(&cmd[2]);
        uart_send_str("OK: Kd updated\r\n");
    }
    else if (strncmp(cmd, "STATUS", 6) == 0) {
        uart_send_telemetry(g_vout_v, g_iout_a, g_setpoint_v,
            (float)TIM1->CCR1 * 100.0f / (float)PWM_PERIOD);
    }
    else if (strncmp(cmd, "STOP", 4) == 0) {
        pwm_disable();
        uart_send_str("OK: PWM stopped\r\n");
    }
    else if (strncmp(cmd, "START", 5) == 0) {
        if (g_fault) {
            uart_send_str("ERR: clear fault first\r\n");
        } else {
            pid_reset(&g_pid);
            pwm_enable();
            uart_send_str("OK: PWM started\r\n");
        }
    }
    else {
        uart_send_str("ERR: unknown command\r\n");
    }

    return true;
}
