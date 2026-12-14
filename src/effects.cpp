// =====================================================================
//  effects.cpp  --  lighting-effects engine
//
//  Every 10 ms each "leader" output (a normal output, or the first output
//  of a group) runs its effect, producing an 8-bit value per output.
//  That value is multiplied by an on/off fade envelope and the output's
//  brightness setting, then gamma corrected to a 12-bit PCA9685 value.
// =====================================================================
#include "effects.h"

#define TICK_MS  10
#define ENV_MAX  25500u          // envelope full scale (255 * 100)

struct Chan {
    uint8_t  val;      // effect output 0..255
    uint8_t  tgt;      // effect scratch: target level / sub-state
    uint8_t  phase;    // effect scratch: step in sequence (0xFF = just started)
    uint8_t  aux;      // effect scratch: counter / direction
    uint16_t cnt;      // effect scratch: countdown in ticks, or an angle
    uint16_t env;      // fade envelope 0..ENV_MAX
    bool     active;   // commanded state (event / input / clock)
};

static OutputConfig cfg[NUM_OUTPUTS];
static Chan         st[NUM_OUTPUTS];
static uint8_t      owner[NUM_OUTPUTS];
static uint16_t     pwmOut[NUM_OUTPUTS];
static uint32_t     lastTick;
static uint16_t     rngState = 0xACE1;
static uint8_t      sp = 5;             // speed of the output currently being run

// ---------- small helpers ---------------------------------------------
static uint16_t rng() {                 // xorshift16
    rngState ^= rngState << 7;
    rngState ^= rngState >> 9;
    rngState ^= rngState << 8;
    return rngState;
}
static uint16_t rnd(uint16_t n) { return n ? rng() % n : 0; }
static uint16_t rr(uint16_t lo, uint16_t hi) { return lo + rnd(hi - lo + 1); }

// Scale a duration (ticks at speed 5) by the current speed setting.
static uint16_t S(uint16_t t) {
    uint32_t r = (uint32_t)t * 5 / sp;
    return r ? (uint16_t)r : 1;
}
// Countdown timer: true when expired (caller reloads c.cnt).
static bool due(Chan &c) {
    if (c.cnt) { c.cnt--; return false; }
    return true;
}
// Advance a phase counter 0..n-1 with wrap; 0xFF (fresh start) -> 0.
static uint8_t inc(uint8_t p, uint8_t n) { return (p >= n - 1) ? 0 : p + 1; }

static bool isGroupEffect(uint8_t e) { return e >= FX_G_CHASE && e < FX_COUNT; }

static uint8_t groupLen(uint8_t i) {
    if (!isGroupEffect(cfg[i].effect)) return 1;
    uint8_t n = cfg[i].groupSize;
    if (n < 1) n = 1;
    if (i + n > NUM_OUTPUTS) n = NUM_OUTPUTS - i;
    return n;
}

static void resetState(uint8_t i) {
    uint8_t n = groupLen(i);
    for (uint8_t k = 0; k < n; k++) {
        Chan &m = st[i + k];
        m.val = 0; m.tgt = 0; m.phase = 0xFF; m.aux = 0; m.cnt = 0;
    }
}

// ---------- the effects -------------------------------------------------
static void runEffect(uint8_t i) {
    Chan &c = st[i];
    const uint8_t n = groupLen(i);
    sp = cfg[i].speed ? cfg[i].speed : 5;

    switch (cfg[i].effect) {

    case FX_OFF:
        c.val = 0;
        break;

    case FX_STEADY:
        c.val = 255;
        break;

    case FX_BLINK:
    case FX_BLINK_ALT:
        if (due(c)) { c.phase = inc(c.phase, 2); c.cnt = S(50); }
        c.val = ((c.phase == 0) == (cfg[i].effect == FX_BLINK)) ? 255 : 0;
        break;

    case FX_STROBE:                                  // 30 ms flash, ~1 s period
        if (due(c)) { c.phase = inc(c.phase, 2); c.cnt = c.phase ? S(97) : 3; }
        c.val = c.phase == 0 ? 255 : 0;
        break;

    case FX_DOUBLE_STROBE:                           // flash-gap-flash-pause
        if (due(c)) {
            c.phase = inc(c.phase, 4);
            c.cnt = (c.phase == 3) ? S(90) : (c.phase == 1 ? 8 : 3);
        }
        c.val = (c.phase == 0 || c.phase == 2) ? 255 : 0;
        break;

    case FX_FIRE:
        if (due(c)) { c.tgt = rr(60, 255); c.cnt = S(rr(2, 7)); }
        c.val += ((int16_t)c.tgt - c.val) / 2;
        break;

    case FX_GAS_LAMP:
        if (due(c)) {
            c.tgt = rnd(30) == 0 ? rr(110, 160) : rr(200, 255);
            c.cnt = S(rr(4, 12));
        }
        c.val += ((int16_t)c.tgt - c.val) / 4;
        break;

    case FX_FUSEE:
        if (due(c)) { c.tgt = rr(110, 255); c.cnt = S(rr(1, 3)); }
        c.val += ((int16_t)c.tgt - c.val) * 3 / 4;
        break;

    case FX_FLUOR_START:
        if (c.phase == 0xFF) { c.phase = 0; c.aux = rr(3, 8); c.tgt = 0; c.cnt = S(rr(10, 40)); }
        if (c.phase == 0) {                          // sputtering
            if (due(c)) {
                if (c.tgt) {
                    c.tgt = 0;
                    c.cnt = S(rr(5, 40));
                    if (c.aux) c.aux--; else c.phase = 1;
                } else {
                    c.tgt = 1;
                    c.cnt = rr(1, 5);
                }
            }
            c.val = c.tgt ? 255 : 18;                // faint glow between flashes
        } else {
            c.val = 255;                             // lit
        }
        break;

    case FX_FLUOR_BAD:
        if (due(c)) {
            if (c.aux) { c.aux--; c.tgt ^= 1; c.cnt = rr(1, 6); }
            else       { c.tgt = 1; c.cnt = S(rr(50, 600)); c.aux = rr(1, 6) * 2; }
        }
        c.val = c.tgt ? 255 : 25;
        break;

    case FX_WELDER:
        if (due(c)) { c.phase = inc(c.phase, 2); c.cnt = c.phase ? S(rr(80, 600)) : S(rr(30, 250)); }
        if (c.phase == 0) {                          // arc: crackle every 1-3 ticks
            if (c.aux) c.aux--;
            else { c.aux = rnd(3); c.val = (rng() & 1) ? rr(160, 255) : rr(0, 60); }
        } else {                                     // pause: afterglow dies away
            c.val = c.val > 8 ? c.val - 8 : 0;
        }
        break;

    case FX_PHOTOGRAPHER:
        if (due(c)) { c.phase = inc(c.phase, 2); c.cnt = c.phase ? 2 : S(rr(150, 900)); }
        c.val = c.phase == 1 ? 255 : 0;
        break;

    case FX_ROTARY_BEACON: {                         // 1 revolution per second
        c.cnt += (uint16_t)(655u * sp / 5);
        uint8_t a = c.cnt >> 8;
        uint16_t v = (a < 128 ? a : 255 - a) * 2;    // triangle 0..254
        v = (v * v) >> 8;                            // sharpen to a narrow beam
        v = (v * v) >> 8;
        c.val = v < 12 ? 12 : v;
        break;
    }

    case FX_PULSE: {                                 // 3 s breathing cycle
        c.cnt += (uint16_t)(218u * sp / 5);
        uint8_t a = c.cnt >> 8;
        c.val = (a < 128 ? a : 255 - a) * 2;
        break;
    }

    case FX_TOWER_BEACON: {                          // 4 s: rise 1 s, hold .5 s, fall 1 s, dark 1.5 s
        uint16_t P = S(400);
        if (++c.cnt >= P) c.cnt = 0;
        uint16_t p = (uint32_t)c.cnt * 400 / P;
        if      (p < 100) c.val = p * 255 / 100;
        else if (p < 150) c.val = 255;
        else if (p < 250) c.val = (250 - p) * 255 / 100;
        else              c.val = 0;
        break;
    }

    case FX_RANDOM_ONOFF:                            // switch every ~3-30 s
        if (due(c)) { c.tgt = rnd(100) < 60; c.cnt = S(rr(300, 3000)); }
        c.val = c.tgt ? 255 : 0;
        break;

    case FX_LIGHTNING:
        if (c.phase == 0xFF) { c.phase = 0; c.cnt = S(rr(50, 300)); }
        if (due(c)) {
            if (c.phase == 0)  { c.phase = 1; c.aux = rr(1, 4); c.tgt = 0; }
            else if (c.tgt)    {
                c.tgt = 0;
                if (--c.aux == 0) { c.phase = 0; c.cnt = S(rr(200, 1200)); }
                else c.cnt = rr(3, 15);
            }
            else               { c.tgt = rr(150, 255); c.cnt = rr(1, 5); }
        }
        c.val = c.tgt;
        break;

    case FX_LAMP_WARMUP: {                           // ~30 s from dim to full
        uint16_t T = S(3000);
        if (c.cnt < T) {
            c.cnt++;
            uint16_t v = 20 + (uint32_t)235 * c.cnt / T;
            if (c.cnt < T / 4 && rnd(25) == 0) v /= 2;   // unstable while cold
            c.val = v;
        } else {
            c.val = 255;
        }
        break;
    }

    case FX_NEON:
        if (c.aux) { c.aux--; c.val = 0; }
        else {
            c.val = 255;
            if (rnd(S(600)) == 0) c.aux = rr(1, 5);
        }
        break;

    case FX_TV:
        if (due(c)) { c.val = rr(40, 255); c.cnt = S(rr(4, 40)); }
        break;

    case FX_EMERGENCY:                               // 4 x (50 ms on, 50 ms off), 400 ms pause
        if (due(c)) { c.phase = inc(c.phase, 9); c.cnt = (c.phase == 8) ? S(40) : S(5); }
        c.val = (c.phase < 8 && !(c.phase & 1)) ? 255 : 0;
        break;

    // ---------------- group effects ---------------------------------
    case FX_G_CHASE:
        if (due(c)) { c.phase = inc(c.phase, n); c.cnt = S(25); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = (k == c.phase) ? 255 : 0;
        break;

    case FX_G_ALTERNATE:
        if (due(c)) { c.phase = inc(c.phase, 2); c.cnt = S(50); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = ((k & 1) == c.phase) ? 255 : 0;
        break;

    case FX_G_TRAFFIC: {                             // outputs: green, yellow, red
        static const uint16_t dur[3] = { 1500, 400, 1500 };
        if (due(c)) { c.phase = inc(c.phase, 3); c.cnt = S(dur[c.phase]); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = (k == c.phase) ? 255 : 0;
        break;
    }

    case FX_G_INTERSECTION: {                        // outputs: A green, A yellow, A red, B green, B yellow, B red
        static const uint16_t dur[6] = { 1500, 400, 100, 1500, 400, 100 };
        static const uint8_t  aSt[6] = { 0, 1, 2, 2, 2, 2 };
        static const uint8_t  bSt[6] = { 2, 2, 2, 0, 1, 2 };
        if (due(c)) { c.phase = inc(c.phase, 6); c.cnt = S(dur[c.phase]); }
        for (uint8_t k = 0; k < n; k++) {
            bool on = (k < 3) ? (k == aSt[c.phase]) : (k < 6 && (k - 3) == bSt[c.phase]);
            st[i + k].val = on ? 255 : 0;
        }
        break;
    }

    case FX_G_EMERGENCY:                             // quad flash, alternating sides
        if (due(c)) {
            c.phase = inc(c.phase, 9);
            if (c.phase == 0) c.aux ^= 1;
            c.cnt = (c.phase == 8) ? S(15) : S(5);
        }
        for (uint8_t k = 0; k < n; k++)
            st[i + k].val = ((k & 1) == c.aux && c.phase < 8 && !(c.phase & 1)) ? 255 : 0;
        break;

    case FX_G_TV:                                    // independent flicker per LED
        for (uint8_t k = 0; k < n; k++) {
            Chan &m = st[i + k];
            if (due(m)) { m.val = rr(30, 255); m.cnt = S(rr(4, 40)); }
        }
        break;

    case FX_G_RANDOM:                                // independent random on/off per light
        for (uint8_t k = 0; k < n; k++) {
            Chan &m = st[i + k];
            if (due(m)) { m.tgt = rnd(100) < 55; m.cnt = S(rr(300, 3000)); }
            m.val = m.tgt ? 255 : 0;
        }
        break;

    case FX_G_MARQUEE:
        if (due(c)) { c.phase = inc(c.phase, 3); c.cnt = S(20); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = (k % 3 == c.phase) ? 255 : 0;
        break;

    case FX_G_SCANNER:
        if (c.phase == 0xFF) { c.phase = 0; c.aux = 0; }
        if (due(c)) {
            c.cnt = S(8);
            if (n > 1) {
                if (c.aux == 0) { if (c.phase + 1 >= n) { c.aux = 1; c.phase--; } else c.phase++; }
                else            { if (c.phase == 0)     { c.aux = 0; c.phase++; } else c.phase--; }
            }
        }
        for (uint8_t k = 0; k < n; k++) st[i + k].val -= st[i + k].val >> 3;   // fading tail
        st[i + c.phase].val = 255;
        break;

    case FX_G_RUNWAY:                                // strobe each light in turn, then pause
        if (due(c)) { c.phase = inc(c.phase, n + 1); c.cnt = (c.phase < n) ? S(4) : S(50); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = (k == c.phase) ? 255 : 0;
        break;

    case FX_G_SEQ_ON:                                // light up one by one, then stay on
        if (c.phase == 0xFF) { c.phase = 0; c.cnt = S(rr(20, 150)); }
        if (c.phase < n && due(c)) { c.phase++; c.cnt = S(rr(20, 150)); }
        for (uint8_t k = 0; k < n; k++) st[i + k].val = (k < c.phase) ? 255 : 0;
        break;

    default:
        c.val = 0;
        break;
    }
}

// ---------- public API -------------------------------------------------
namespace Fx {

void begin(uint16_t seed) {
    rngState = seed ? seed : 0xACE1;
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        cfg[i] = { FX_STEADY, 100, 5, 2, 1 };
        st[i] = {};
        st[i].phase = 0xFF;
        owner[i] = i;
        pwmOut[i] = 0;
    }
    lastTick = millis();
}

void setConfig(uint8_t ch, const OutputConfig &c) {
    if (ch >= NUM_OUTPUTS) return;
    bool restart = (c.effect != cfg[ch].effect) || (c.groupSize != cfg[ch].groupSize);
    cfg[ch] = c;
    if (cfg[ch].effect >= FX_COUNT) cfg[ch].effect = FX_OFF;
    if (restart) resetState(ch);
}

void rebuildGroups() {
    uint8_t old[NUM_OUTPUTS];
    memcpy(old, owner, sizeof(old));
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) owner[i] = i;
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        if (owner[i] != i) continue;                 // already a member of an earlier group
        uint8_t n = groupLen(i);
        for (uint8_t k = 1; k < n; k++) owner[i + k] = i;
    }
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        if (owner[i] != old[i]) {                    // membership changed: start clean
            resetState(owner[i]);
            if (owner[i] == i) resetState(i);
        }
    }
}

void setActive(uint8_t ch, bool on) { if (ch < NUM_OUTPUTS) st[ch].active = on; }
bool isActive(uint8_t ch)           { return ch < NUM_OUTPUTS && st[ch].active; }
uint8_t leaderOf(uint8_t ch)        { return ch < NUM_OUTPUTS ? owner[ch] : 0; }
const uint16_t *pwm()               { return pwmOut; }

bool tick() {
    uint32_t now = millis();
    if ((uint32_t)(now - lastTick) < TICK_MS) return false;
    lastTick += TICK_MS;
    if ((uint32_t)(now - lastTick) > 100) lastTick = now;   // don't try to catch up after a stall

    // 1. envelopes and effects, for leaders only
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        if (owner[i] != i) continue;
        Chan &c = st[i];
        uint16_t target = c.active ? ENV_MAX : 0;
        if (c.env != target) {
            if (c.env == 0) resetState(i);           // starting from dark: restart the effect
            uint16_t step = cfg[i].fade ? ENV_MAX / ((uint16_t)cfg[i].fade * (100 / TICK_MS)) : ENV_MAX;
            if (c.env < target) c.env = (target - c.env > step) ? c.env + step : target;
            else                c.env = (c.env - target > step) ? c.env - step : target;
        }
        if (c.env) runEffect(i);
        else {
            uint8_t n = groupLen(i);
            for (uint8_t k = 0; k < n; k++) st[i + k].val = 0;
        }
    }

    // 2. value x envelope x brightness -> gamma -> 12-bit PWM
    for (uint8_t ch = 0; ch < NUM_OUTPUTS; ch++) {
        uint8_t  env = st[owner[ch]].env / 100;                        // 0..255
        uint32_t lin = (uint16_t)st[ch].val * env;                     // 0..65025
        lin = lin * cfg[ch].brightness / 100;
        uint16_t out;
        if (lin >= 65025UL) out = 4095;
        else {
            uint16_t l = lin >> 4;                                     // 0..4064
            out = ((uint32_t)l * l) >> 12;                             // gamma 2.0
            if (out == 0 && lin) out = 1;
        }
        pwmOut[ch] = out;
    }
    return true;
}

} // namespace Fx
