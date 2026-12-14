// =====================================================================
//  fastclock.cpp
// =====================================================================
#include "fastclock.h"

void FastClock::select(uint8_t which) {
    if (which > 4) which = 0;
    if (which != sel_) { valid_ = false; running_ = true; rateQ_ = 4; }
    sel_ = which;
}

void FastClock::clockPrefix(uint8_t out[6]) const {
    out[0] = 0x01; out[1] = 0x01; out[2] = 0x00; out[3] = 0x00; out[4] = 0x01;
    out[5] = sel_ ? sel_ - 1 : 0;                // 00 fast, 01 real-time, 02/03 alternates
}

void FastClock::setTime(uint16_t m) {
    if (!valid_) {
        jumped_ = true;
    } else if (m == minute_) {
        // report for the minute we're in -- just re-align the seconds
    } else if (m == (minute_ + 1) % 1440 && rateQ_ > 0) {
        // normal progression, our local clock was slightly slow
    } else {
        jumped_ = true;
    }
    if (m != minute_ || jumped_) changed_ = true;
    minute_ = m;
    fastMs_ = 0;
    valid_ = true;
    lastMs_ = millis();
}

bool FastClock::handleEvent(const uint8_t *e) {
    if (!sel_) return false;
    uint8_t p[6];
    clockPrefix(p);
    if (memcmp(e, p, 6) != 0) return false;
    uint8_t hi = e[6], lo = e[7];
    if (hi <= 23 && lo <= 59) {                          // Report Time
        setTime(hi * 60 + lo);
    } else if ((hi & 0xF0) == 0x40) {                    // Report Rate (12-bit signed, x4)
        int16_t r = ((hi & 0x0F) << 8) | lo;
        if (r & 0x800) r |= 0xF000;
        rateQ_ = r;
    } else if (hi == 0xF0 && lo == 0x01) {               // Stop
        running_ = false;
    } else if (hi == 0xF0 && lo == 0x02) {               // Start
        running_ = true;
        lastMs_ = millis();
    }
    return true;
}

bool FastClock::update(bool &jumped) {
    uint32_t now = millis();
    uint32_t dt = now - lastMs_;
    lastMs_ = now;
    if (valid_ && running_ && rateQ_ != 0 && dt) {
        fastMs_ += (int32_t)dt * rateQ_ / 4;
        uint8_t steps = 0;
        while (fastMs_ >= 60000L) { fastMs_ -= 60000L; minute_ = (minute_ + 1) % 1440; steps++; }
        while (fastMs_ < 0)       { fastMs_ += 60000L; minute_ = minute_ ? minute_ - 1 : 1439; jumped_ = true; steps++; }
        if (steps) { changed_ = true; if (steps > 1) jumped_ = true; }
    }
    bool c = changed_;
    jumped = jumped_;
    changed_ = jumped_ = false;
    return c;
}
