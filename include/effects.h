// =====================================================================
//  effects.h  --  lighting-effects engine (16 or 32 outputs, 100 Hz frame rate)
// =====================================================================
#pragma once
#include <Arduino.h>
#include "config.h"             // NUM_OUTPUTS (16 or 32)

// Effect numbers. These values are stored in EEPROM and listed in the CDI
// (main.cpp) -- keep the two in step and only ever append new effects.
enum EffectId : uint8_t {
    FX_OFF = 0,          // output disabled
    FX_STEADY,           // steady on
    FX_BLINK,            // 50/50 blink, starts lit
    FX_BLINK_ALT,        // 50/50 blink, starts dark (pair with FX_BLINK)
    FX_STROBE,           // single short flash
    FX_DOUBLE_STROBE,    // two short flashes
    FX_FIRE,             // flickering fire
    FX_GAS_LAMP,         // gentle gas lamp / candle flicker
    FX_FLUOR_START,      // fluorescent tube: sputters, then steady
    FX_FLUOR_BAD,        // fluorescent tube with a failing starter
    FX_WELDER,           // arc welder
    FX_PHOTOGRAPHER,     // camera flash at random intervals
    FX_ROTARY_BEACON,    // rotating beacon / Mars light sweep
    FX_PULSE,            // slow breathing
    FX_TOWER_BEACON,     // obstruction beacon: fade up, hold, fade down
    FX_RANDOM_ONOFF,     // room light switching on and off at random
    FX_LIGHTNING,        // random lightning flashes
    FX_LAMP_WARMUP,      // mercury-vapor / sodium street lamp warm-up
    FX_NEON,             // neon sign with an occasional flicker
    FX_TV,               // TV glow (single LED)
    FX_FUSEE,            // railroad fusee / flare
    FX_EMERGENCY,        // police-style quad flash (single LED)
    // ---- group effects: use this output plus the next (Group size - 1) ----
    FX_G_CHASE,          // one light at a time, in sequence
    FX_G_ALTERNATE,      // odd/even lights alternate (crossing flasher, wig-wag)
    FX_G_TRAFFIC,        // traffic signal: green, yellow, red
    FX_G_INTERSECTION,   // two-way intersection: G/Y/R + G/Y/R (6 lights)
    FX_G_EMERGENCY,      // alternating quad flash left/right
    FX_G_TV,             // multi-LED TV (e.g. RGB) -- each LED flickers independently
    FX_G_RANDOM,         // building: each light switches on/off at random
    FX_G_MARQUEE,        // theater marquee chase (every third light)
    FX_G_SCANNER,        // back-and-forth scanner with fading tail
    FX_G_RUNWAY,         // sequenced runway strobes ("rabbit")
    FX_G_SEQ_ON,         // lights come on one after another and stay on
    FX_COUNT
};

struct OutputConfig {
    uint8_t effect;      // EffectId
    uint8_t brightness;  // 0..100 %
    uint8_t speed;       // 1..10, 5 = normal
    uint8_t fade;        // on/off fade time in 0.1 s (0..50)
    uint8_t groupSize;   // 1..NUM_OUTPUTS, used by group effects
};

namespace Fx {
    void begin(uint16_t seed);
    void setConfig(uint8_t ch, const OutputConfig &c);  // call rebuildGroups() afterwards
    void rebuildGroups();
    void setActive(uint8_t ch, bool on);
    bool isActive(uint8_t ch);
    uint8_t leaderOf(uint8_t ch);          // which output controls this one
    bool tick();                            // advance one 10 ms frame when due
    const uint16_t *pwm();                  // NUM_OUTPUTS values, 0..4095 (gamma corrected)
}
