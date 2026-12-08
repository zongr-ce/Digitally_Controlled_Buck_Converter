/**
 * @file    oled.h
 * @brief   SSD1306 128×64 OLED driver over I2C (address 0x3C).
 *
 * Display layout (128×64 pixels, 8 pages of 8 rows each)
 * -------------------------------------------------------
 *   Line 0 (page 0–1):  "Buck Converter"  (title)
 *   Line 1 (page 2–3):  "Vout:  x.xx V"
 *   Line 2 (page 4–5):  "Iout:  x.xx A"
 *   Line 3 (page 6–7):  "SP:    x.xx V  [OK/FAULT]"
 *
 * The driver uses a 128×64 framebuffer in RAM.  oled_render() flushes
 * the entire buffer to the display in one DMA-friendly I2C burst.
 * The 5×7 font is embedded as a 96-char ASCII table.
 *
 * Refresh rate: called from main loop every OLED_REFRESH_MS (100 ms).
 */

#ifndef OLED_H
#define OLED_H

#include <stdint.h>
#include <stdbool.h>

/* SSD1306 I2C address (SA0 tied to GND → 0x3C, or VCC → 0x3D)               */
#define OLED_I2C_ADDR    0x3CU

/* Display geometry */
#define OLED_WIDTH       128U
#define OLED_HEIGHT      64U
#define OLED_PAGES       (OLED_HEIGHT / 8U)   /* 8 pages                      */

/**
 * @brief  Send the SSD1306 init sequence and clear the display.
 *         Must be called after i2c_init().
 */
void oled_init(void);

/**
 * @brief  Clear the local framebuffer (does not send to display).
 */
void oled_clear(void);

/**
 * @brief  Flush the framebuffer to the display over I2C.
 */
void oled_render(void);

/**
 * @brief  Draw a null-terminated ASCII string at page row (0–7) and col (0–127).
 *         Characters are 6 px wide (5 px glyph + 1 px gap).
 */
void oled_draw_str(uint8_t page, uint8_t col, const char *str);

/**
 * @brief  Update the display with the latest buck converter readings.
 *         Clears the buffer, writes four lines, and calls oled_render().
 *
 * @param  vout      Measured output voltage (V).
 * @param  iout      Measured output current (A).
 * @param  setpoint  Target voltage (V).
 * @param  fault     True if a fault condition is active.
 */
void oled_print_status(float vout, float iout, float setpoint, bool fault);

#endif /* OLED_H */
