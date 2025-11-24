/**
 * @file NeoPixel.h
 * @brief WS2812B NeoPixel LED driver for CC2652R
 * 
 * This library provides functions to control WS2812B RGB LEDs
 * using GPIO bit-banging on the CC2652R microcontroller.
 */

#ifndef NEOPIXEL_H
#define NEOPIXEL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the NeoPixel library
 * @return true if initialization successful, false otherwise
 */
bool NeoPixel_init(void);

/**
 * @brief Set color of a single LED
 * @param ledIndex Index of the LED (0-based)
 * @param red Red component (0-255)
 * @param green Green component (0-255)
 * @param blue Blue component (0-255)
 */
void NeoPixel_setPixelColor(uint8_t ledIndex, uint8_t red, uint8_t green, uint8_t blue);

/**
 * @brief Set all LEDs to the same color
 * @param red Red component (0-255)
 * @param green Green component (0-255)
 * @param blue Blue component (0-255)
 */
void NeoPixel_setAllPixels(uint8_t red, uint8_t green, uint8_t blue);

/**
 * @brief Update the LED strip with buffered colors
 */
void NeoPixel_show(void);

/**
 * @brief Clear all LEDs (turn off)
 */
void NeoPixel_clear(void);

/**
 * @brief Get the number of LEDs
 * @return Number of LEDs in the strip
 */
uint8_t NeoPixel_getNumLeds(void);

#ifdef __cplusplus
}
#endif

#endif /* NEOPIXEL_H */
