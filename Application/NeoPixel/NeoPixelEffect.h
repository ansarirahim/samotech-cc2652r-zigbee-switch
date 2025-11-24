/**
 * @file NeoPixelEffect.h
 * @brief NeoPixel visual effects and animations
 * 
 * This library provides animation effects for NeoPixel LEDs
 */

#ifndef NEOPIXELEFFECT_H
#define NEOPIXELEFFECT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start a pulsing animation
 * @param red Red component (0-255)
 * @param green Green component (0-255)
 * @param blue Blue component (0-255)
 * @param periodMs Period of one pulse cycle in milliseconds
 */
void NeoPixelEffect_startPulse(uint8_t red, uint8_t green, uint8_t blue, uint16_t periodMs);

/**
 * @brief Stop any running animation
 */
void NeoPixelEffect_stop(void);

/**
 * @brief Update animation state (call periodically from timer)
 */
void NeoPixelEffect_update(void);

#ifdef __cplusplus
}
#endif

#endif /* NEOPIXELEFFECT_H */
