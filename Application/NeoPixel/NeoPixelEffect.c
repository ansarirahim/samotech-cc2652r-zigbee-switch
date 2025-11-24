/**
 * @file NeoPixelEffect.c
 * @brief NeoPixel visual effects implementation
 * 
 * TODO: This is a stub implementation.
 */

#include ""NeoPixelEffect.h""
#include ""NeoPixel.h""

static bool effectRunning = false;
static uint8_t effectRed = 0;
static uint8_t effectGreen = 0;
static uint8_t effectBlue = 0;
static uint16_t effectPeriod = 0;

void NeoPixelEffect_startPulse(uint8_t red, uint8_t green, uint8_t blue, uint16_t periodMs)
{
    effectRed = red;
    effectGreen = green;
    effectBlue = blue;
    effectPeriod = periodMs;
    effectRunning = true;
}

void NeoPixelEffect_stop(void)
{
    effectRunning = false;
}

void NeoPixelEffect_update(void)
{
    if (!effectRunning) {
        return;
    }
    
    // TODO: Implement pulsing animation
    // For now, just set static color
    NeoPixel_setAllPixels(effectRed, effectGreen, effectBlue);
    NeoPixel_show();
}
