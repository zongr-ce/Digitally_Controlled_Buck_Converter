/**
 * @file    uart.h
 * @brief   USART2 driver — command reception and telemetry transmission.
 *
 * Hardware
 * --------
 *   PA2 → USART2_TX  (AF7) — connected to ST-Link → PC virtual COM port
 *   PA3 → USART2_RX  (AF7)
 *   Baud: 115200, 8N1
 *
 * Command protocol (ASCII, newline-terminated)
 * --------------------------------------------
 *   "V=<value>\n"    Set output voltage setpoint (1.8–10.0 V)
 *                    Example: "V=5.0\n"
 *
 *   "P=<kp>\n"       Update PID Kp gain at runtime
 *   "I=<ki>\n"       Update PID Ki gain at runtime
 *   "D=<kd>\n"       Update PID Kd gain at runtime
 *
 *   "STATUS\n"       Request one telemetry line immediately
 *   "STOP\n"         Disable PWM (SD_EN low), enter safe idle
 *   "START\n"        Re-enable PWM after a STOP or fault
 *
 * Telemetry output (sent every 500 ms automatically)
 * ---------------------------------------------------
 *   "VOUT=<V> IOUT=<A> SP=<V> DUTY=<pct>\n"
 *
 * Reception uses a lightweight ring buffer with USART2 RX interrupt.
 * Transmission is polling (TX FIFO check) — acceptable at 115200 baud.
 */

#ifndef UART_H
#define UART_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  Initialise USART2 at 115200 baud, 8N1, RX interrupt enabled.
 */
void uart_init(void);

/**
 * @brief  Transmit a null-terminated string (blocking, polling TX).
 */
void uart_send_str(const char *s);

/**
 * @brief  Transmit a formatted "label=value\n" float line.
 *         Example: uart_send_float("VOUT", 5.02f)  →  "VOUT=5.02\n"
 */
void uart_send_float(const char *label, float val);

/**
 * @brief  Transmit the full telemetry line.
 *         "VOUT=x.xx IOUT=x.xx SP=x.xx DUTY=xx.x\n"
 */
void uart_send_telemetry(float vout, float iout, float setpoint, float duty_pct);

/**
 * @brief  Poll the RX ring buffer for a complete command line.
 *         Non-blocking.  Returns true if a command was parsed and the action
 *         (setpoint update, gain change, START/STOP) was applied.
 *         Call this from the main loop, not from an ISR.
 */
bool uart_poll_command(void);

/**
 * @brief  USART2 IRQ handler — must be called from USART2_IRQHandler() in
 *         the interrupt vector table (or placed directly there).
 */
void uart_irq_handler(void);

#endif /* UART_H */
