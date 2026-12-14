// =====================================================================
//  pca9685.cpp
// =====================================================================
#include "pca9685.h"
#include <Wire.h>

#define REG_MODE1      0x00
#define REG_MODE2      0x01
#define REG_LED0       0x06
#define REG_ALL_OFF_H  0xFD
#define REG_PRESCALE   0xFE
#define MODE1_AI       0x20      // register auto-increment
#define MODE1_SLEEP    0x10
#define MODE2_INVRT    0x10
#define MODE2_OUTDRV   0x04      // totem-pole outputs
#define CH_PER_WRITE   16        // 1 + 16*4 bytes fits the ESP32's 128-byte Wire buffer

static uint8_t  nBoards = 0;
static uint8_t  addr[PCA9685_MAX_BOARDS];
static uint8_t  present = 0;
static uint16_t written[PCA9685_MAX_BOARDS * 16];
static uint32_t invertMask = 0;

static bool writeReg(uint8_t a, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(a);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool initBoard(uint8_t a, bool commonAnode, uint8_t prescale) {
    if (!writeReg(a, REG_MODE1, MODE1_SLEEP | MODE1_AI)) return false;   // sleep to set prescaler
    writeReg(a, REG_PRESCALE, prescale < 3 ? 3 : prescale);
    writeReg(a, REG_ALL_OFF_H, 0x10);                                    // everything off
    // Sourcing LEDs (anode on the pin): totem-pole, not inverted.
    // Sinking LEDs (cathode on the pin): inverted, so "on time" = pin low.
    writeReg(a, REG_MODE2, commonAnode ? (MODE2_INVRT | MODE2_OUTDRV) : MODE2_OUTDRV);
    writeReg(a, REG_MODE1, MODE1_AI);                                    // wake up
    return true;
}

namespace Pca9685 {

uint8_t begin(const uint8_t *addrs, uint8_t count, bool commonAnode, uint8_t prescale) {
    nBoards = count > PCA9685_MAX_BOARDS ? PCA9685_MAX_BOARDS : count;
    present = 0;
    for (uint8_t b = 0; b < nBoards; b++) {
        addr[b] = addrs[b];
        if (initBoard(addr[b], commonAnode, prescale)) present |= 1 << b;
    }
    delayMicroseconds(600);                                  // oscillator start-up
    for (uint8_t i = 0; i < nBoards * 16; i++) written[i] = 0xFFFF;   // force the first update
    return present;
}

uint8_t presentMask() { return present; }

void setInvertMask(uint32_t mask) {
    uint32_t changed = mask ^ invertMask;
    invertMask = mask;
    for (uint8_t i = 0; i < PCA9685_MAX_BOARDS * 16; i++)
        if (changed & (1UL << i)) written[i] = 0xFFFF;       // resend on the next update
}

void update(const uint16_t *v) {
    for (uint8_t b = 0; b < nBoards; b++) {
        if (!(present & (1 << b))) continue;
        // this board's 16 values, with per-output inversion applied
        uint16_t bv[16];
        for (uint8_t k = 0; k < 16; k++) {
            uint16_t x = v[16 * b + k];
            if (x > 4095) x = 4095;
            bv[k] = (invertMask & (1UL << (16 * b + k))) ? 4095 - x : x;
        }
        uint16_t *bw = written + 16 * b;
        uint8_t ch = 0;
        while (ch < 16) {
            if (bv[ch] == bw[ch]) { ch++; continue; }
            // one I2C write covers every channel from here up to the last changed one
            uint8_t end = 16;
            while (end > ch + 1 && bv[end - 1] == bw[end - 1]) end--;
            if (end - ch > CH_PER_WRITE) end = ch + CH_PER_WRITE;
            Wire.beginTransmission(addr[b]);
            Wire.write(REG_LED0 + 4 * ch);
            for (uint8_t k = ch; k < end; k++) {
                uint16_t x = bv[k];
                if (x >= 4095)   { Wire.write(0); Wire.write(0x10); Wire.write(0); Wire.write(0); }    // full on
                else if (x == 0) { Wire.write(0); Wire.write(0);    Wire.write(0); Wire.write(0x10); } // full off
                else {
                    // stagger each channel's turn-on point to spread the current draw
                    uint16_t on  = (k * 256) & 0x0FFF;
                    uint16_t off = (on + x) & 0x0FFF;
                    Wire.write(on & 0xFF);  Wire.write(on >> 8);
                    Wire.write(off & 0xFF); Wire.write(off >> 8);
                }
                bw[k] = x;
            }
            if (Wire.endTransmission() != 0) {
                for (uint8_t k = ch; k < end; k++) bw[k] = 0xFFFF;   // retry next frame
            }
            ch = end;
        }
    }
}

} // namespace Pca9685
