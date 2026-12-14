// =====================================================================
//  inputs.cpp
// =====================================================================
#include "inputs.h"
#include "config.h"

#if INPUT_SOURCE == INPUTS_MCP23017
  #include <Wire.h>
#endif

static uint8_t  nInputs = 0;
static uint32_t lastRaw, stable;
static uint32_t lastPoll;

#if INPUT_SOURCE == INPUTS_MCP23017
static const uint8_t mcpAddr[2] = { MCP23017_ADDR_1, MCP23017_ADDR_2 };
static uint8_t mcpPresent = 0;                 // bit mask of boards that answered

static bool mcpWrite(uint8_t a, uint8_t reg, uint8_t v) {
    Wire.beginTransmission(a);
    Wire.write(reg); Wire.write(v);
    return Wire.endTransmission() == 0;
}
static bool mcpRead(uint8_t a, uint16_t &closed) {
    Wire.beginTransmission(a);
    Wire.write(0x12);                                  // GPIOA (then GPIOB)
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)a, (size_t)2, true) != 2) return false;
    uint8_t lo = Wire.read(), hi = Wire.read();
    closed = ~(((uint16_t)hi << 8) | lo);
    return true;
}
#endif

#if INPUT_SOURCE == INPUTS_DIRECT_PINS
static const uint8_t pins[] = DIRECT_INPUT_PINS;
static const uint8_t NPINS = sizeof(pins) < NUM_OUTPUTS ? sizeof(pins) : NUM_OUTPUTS;
#endif

static bool readRaw(uint32_t &closed) {
#if INPUT_SOURCE == INPUTS_MCP23017
    uint32_t v = 0;
    for (uint8_t b = 0; b < 2; b++) {
        if (!(mcpPresent & (1 << b))) continue;
        uint16_t w;
        if (!mcpRead(mcpAddr[b], w)) return false;
        v |= (uint32_t)w << (16 * b);
    }
    closed = v;
    return true;
#elif INPUT_SOURCE == INPUTS_DIRECT_PINS
    uint32_t v = 0;
    for (uint8_t i = 0; i < NPINS; i++) if (digitalRead(pins[i]) == LOW) v |= (1UL << i);
    closed = v;
    return true;
#else
    closed = 0;
    return false;
#endif
}

namespace Inputs {

bool begin() {
#if INPUT_SOURCE == INPUTS_MCP23017
    uint8_t boards = NUM_OUTPUTS / 16;                 // only look for boards we have lights for
    for (uint8_t b = 0; b < boards; b++) {
        uint8_t a = mcpAddr[b];
        if (mcpWrite(a, 0x00, 0xFF) && mcpWrite(a, 0x01, 0xFF)       // IODIRA/B: inputs
         && mcpWrite(a, 0x0C, 0xFF) && mcpWrite(a, 0x0D, 0xFF)) {    // GPPUA/B: pull-ups
            mcpPresent |= 1 << b;
            nInputs = 16 * (b + 1);                     // inputs map to lights by position
        }
    }
#elif INPUT_SOURCE == INPUTS_DIRECT_PINS
    for (uint8_t i = 0; i < NPINS; i++) pinMode(pins[i], INPUT_PULLUP);
    nInputs = NPINS;
#endif
    if (nInputs) { delay(5); readRaw(lastRaw); stable = lastRaw; }
    lastPoll = millis();
    return nInputs > 0;
}

uint8_t count() { return nInputs; }

bool poll(uint32_t &closed) {
    if (!nInputs || (uint32_t)(millis() - lastPoll) < 20) return false;
    lastPoll = millis();
    uint32_t raw;
    if (!readRaw(raw)) return false;
    // a bit is accepted once it reads the same on two polls in a row
    uint32_t same = ~(raw ^ lastRaw);
    stable = (stable & ~same) | (raw & same);
    lastRaw = raw;
    closed = stable;
    return true;
}

} // namespace Inputs
