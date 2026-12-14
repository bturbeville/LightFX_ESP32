// =====================================================================
//  inputs.h  --  optional local switch inputs (debounced), up to 32
// =====================================================================
#pragma once
#include <Arduino.h>

namespace Inputs {
    bool begin();                       // call after Wire.begin(); false if no input hardware
    // Call often. Returns true every 20 ms with fresh debounced levels:
    // bit n set = switch n is closed (input pulled to GND).
    bool poll(uint32_t &closed);
    uint8_t count();                    // number of usable inputs (light n uses input n)
}
