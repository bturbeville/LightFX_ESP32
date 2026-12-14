// =====================================================================
//  pca9685.h  --  PCA9685 driver for one or more boards
//  (only channels that changed are sent over I2C)
// =====================================================================
#pragma once
#include <Arduino.h>

#define PCA9685_MAX_BOARDS 2

namespace Pca9685 {
    // Call Wire.begin() first. Board n drives outputs 16n .. 16n+15.
    // Returns a bit mask of the boards that answered (bit 0 = board 1).
    uint8_t begin(const uint8_t *addrs, uint8_t count, bool commonAnode, uint8_t prescale);
    // Push count*16 channel values (0..4095).
    void update(const uint16_t *values);
    uint8_t presentMask();
    // Bit n set = output n is inverted (value v is sent as 4095 - v).
    void setInvertMask(uint32_t mask);
}
