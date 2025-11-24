/**
 * @file NeoPixel.c
 * @brief WS2812B NeoPixel LED driver implementation
 * 
 * TODO: This is a stub implementation. Need actual WS2812B bit-banging code from Max.
 */

#include ""NeoPixel.h""
#include <ti/drivers/GPIO.h>
#include <string.h>

// TODO: Define the GPIO pin for NeoPixel data line
// This should be configured in SysConfig
// #define NEOPIXEL_DATA_PIN CONFIG_GPIO_NEOPIXEL

#define MAX_LEDS 6

static uint8_t numLeds = MAX_LEDS;
static uint8_t ledBuffer[MAX_LEDS * 3]; // RGB buffer (3 bytes per LED)

bool NeoPixel_init(void)
{
    numLeds = MAX_LEDS;
    memset(ledBuffer, 0, sizeof(ledBuffer));
    
    // TODO: Initialize GPIO pin for NeoPixel
    // GPIO_setConfig(NEOPIXEL_DATA_PIN, GPIO_CFG_OUT_STD | GPIO_CFG_OUT_LOW);
    
    return true;
}

void NeoPixel_setPixelColor(uint8_t ledIndex, uint8_t red, uint8_t green, uint8_t blue)
{
    if (ledIndex >= numLeds) {
        return;
    }
    
    // WS2812B expects GRB order
    uint16_t offset = ledIndex * 3;
    ledBuffer[offset + 0] = green;
    ledBuffer[offset + 1] = red;
    ledBuffer[offset + 2] = blue;
}

void NeoPixel_setAllPixels(uint8_t red, uint8_t green, uint8_t blue)
{
    for (uint8_t i = 0; i < numLeds; i++) {
        NeoPixel_setPixelColor(i, red, green, blue);
    }
}

void NeoPixel_show(void)
{
    // TODO: Implement WS2812B bit-banging protocol
    // This requires precise timing:
    // - 0 bit: 0.4us high, 0.85us low
    // - 1 bit: 0.8us high, 0.45us low
    // - Reset: >50us low
    
    // For now, this is a stub
    // The actual implementation needs to disable interrupts and bit-bang the data
}

void NeoPixel_clear(void)
{
    memset(ledBuffer, 0, sizeof(ledBuffer));
    NeoPixel_show();
}

uint8_t NeoPixel_getNumLeds(void)
{
    return numLeds;
}
