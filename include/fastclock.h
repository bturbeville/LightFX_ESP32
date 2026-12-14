// =====================================================================
//  fastclock.h  --  LCC Broadcast Time consumer
//
//  Listens to the time/rate/start/stop events of one LCC clock and keeps
//  a local copy of the time running between reports, as the OpenLCB
//  Broadcast Time standard expects consumers to do.
// =====================================================================
#pragma once
#include <Arduino.h>

class FastClock {
  public:
    void select(uint8_t which);          // 0 = off, 1 = default fast, 2 = default real-time, 3/4 = alternates
    uint8_t selected() const { return sel_; }
    void clockPrefix(uint8_t out[6]) const;
    bool handleEvent(const uint8_t *eid);     // true if it was an event of this clock
    // Returns true when the minute changed. 'jumped' = time was set / moved
    // backwards / skipped, so windows should be re-evaluated, not just edges.
    bool update(bool &jumped);
    uint16_t minuteOfDay() const { return minute_; }
    bool valid() const { return valid_; }

  private:
    void setTime(uint16_t m);
    uint8_t  sel_ = 0;
    bool     valid_ = false, running_ = true;
    bool     changed_ = false, jumped_ = false;
    int16_t  rateQ_ = 4;                 // rate x 4 (standard's fixed-point format)
    uint16_t minute_ = 0;
    int32_t  fastMs_ = 0;
    uint32_t lastMs_ = 0;
};
