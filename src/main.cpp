// =====================================================================
//  LccLightFX16 -- 16- or 32-output LCC lighting-effects node
//
//  ESP32-WROOM-32 + SN65HVD230 CAN transceiver and/or WiFi + PCA9685 LED drivers,
//  modelled on the feature set of the Logic Rail Technologies Light EFX-16:
//    * 16 outputs per PCA9685 (1 or 2 boards), 33 lighting effects
//    * per-output brightness, speed, fade and power-up state
//    * trigger by LCC event, local switch, or LCC fast-clock time
//    * group consecutive outputs for multi-light effects
//      (traffic signals, crossing flashers, chase lights, TV, ...)
//  Everything is configured from JMRI (or any LCC config tool) via CDI.
//
//  Built on the OpenLCB_Single_Thread library. The order of this file
//  follows the library's example sketches, which it requires.
// =====================================================================
#include <Arduino.h>
#include <stddef.h>
#include <EEPROM.h>
#include <Wire.h>
#include "config.h"
#include "LccTransport.h"    // must precede processCAN.h (defines NOCAN + OlcbCanClass: CAN and/or WiFi)
#include "effects.h"
#include "pca9685.h"
#include "inputs.h"
#include "fastclock.h"

#define OLCB_NO_BLUE_GOLD
#define NUM_EVENT (2 * NUM_OUTPUTS)      // an "on" and an "off" event per output
#define RESET_TO_FACTORY_DEFAULTS 0      // a blank EEPROM is detected automatically

#include "mdebugging.h"
#include "processCAN.h"
#include "processor.h"
#include "OpenLcbCore.h"
#include "OpenLCBHeader.h"

// =====================================================================
//  CDI -- what JMRI shows. MUST match MemStruct below, field for field.
// =====================================================================
extern "C" {
#define N(x) xN(x)
#define xN(x) #x
const char configDefInfo[] PROGMEM =
  CDIheader R"(
    <group>
      <name>Fast Clock</name>
      <description>LCC clock used by the fast-clock on/off times of each light.</description>
      <int size='1'><name>Clock</name><default>1</default>
        <map>
          <relation><property>0</property><value>Not used</value></relation>
          <relation><property>1</property><value>Default Fast Clock</value></relation>
          <relation><property>2</property><value>Default Real-time Clock</value></relation>
          <relation><property>3</property><value>Alternate Clock 1</value></relation>
          <relation><property>4</property><value>Alternate Clock 2</value></relation>
        </map>
      </int>
    </group>
    <group replication=')" N(NUM_OUTPUTS) R"('>
      <name>Lights</name>
      <description>Each light output. Group effects also drive the following outputs (see Group size); those outputs then only use their own Brightness setting.</description>
      <repname>Light </repname>
      <string size='16'><name>Description</name></string>
      <int size='1'><name>Effect</name><default>1</default>
        <map>
          <relation><property>0</property><value>Off (disabled)</value></relation>
          <relation><property>1</property><value>Steady on</value></relation>
          <relation><property>2</property><value>Blink</value></relation>
          <relation><property>3</property><value>Blink, opposite phase</value></relation>
          <relation><property>4</property><value>Strobe</value></relation>
          <relation><property>5</property><value>Double strobe</value></relation>
          <relation><property>6</property><value>Fire</value></relation>
          <relation><property>7</property><value>Gas lamp / candle</value></relation>
          <relation><property>8</property><value>Fluorescent tube starting</value></relation>
          <relation><property>9</property><value>Fluorescent tube, bad starter</value></relation>
          <relation><property>10</property><value>Arc welder</value></relation>
          <relation><property>11</property><value>Photographer flash</value></relation>
          <relation><property>12</property><value>Rotary beacon</value></relation>
          <relation><property>13</property><value>Pulse / breathe</value></relation>
          <relation><property>14</property><value>Tower obstruction beacon</value></relation>
          <relation><property>15</property><value>Random on/off (room light)</value></relation>
          <relation><property>16</property><value>Lightning</value></relation>
          <relation><property>17</property><value>Street lamp warm-up</value></relation>
          <relation><property>18</property><value>Neon sign</value></relation>
          <relation><property>19</property><value>TV</value></relation>
          <relation><property>20</property><value>Fusee / flare</value></relation>
          <relation><property>21</property><value>Emergency quad flash</value></relation>
          <relation><property>22</property><value>Group: chase</value></relation>
          <relation><property>23</property><value>Group: alternating flasher</value></relation>
          <relation><property>24</property><value>Group: traffic signal (G,Y,R)</value></relation>
          <relation><property>25</property><value>Group: intersection (G,Y,R,G,Y,R)</value></relation>
          <relation><property>26</property><value>Group: emergency left/right</value></relation>
          <relation><property>27</property><value>Group: TV (multi/RGB LED)</value></relation>
          <relation><property>28</property><value>Group: random building lights</value></relation>
          <relation><property>29</property><value>Group: marquee chase</value></relation>
          <relation><property>30</property><value>Group: scanner</value></relation>
          <relation><property>31</property><value>Group: runway strobes</value></relation>
          <relation><property>32</property><value>Group: sequential turn-on</value></relation>
        </map>
      </int>
      <int size='1'><name>Brightness (%)</name><min>0</min><max>100</max><default>100</default></int>
      <int size='1'><name>Invert output</name><description>Flips this output's signal: fully off becomes fully on and 20% becomes 80%. For outputs driving an inverting transistor or relay board, or an LED wired the opposite way to the board setting.</description><default>0</default>
        <map>
          <relation><property>0</property><value>Normal</value></relation>
          <relation><property>1</property><value>Inverted</value></relation>
        </map>
      </int>
      <int size='1'><name>Speed</name><description>1 = slowest, 5 = normal, 10 = fastest</description><min>1</min><max>10</max><default>5</default></int>
      <int size='1'><name>Fade on/off time (0.1 s)</name><min>0</min><max>50</max><default>2</default></int>
      <int size='1'><name>Group size</name><description>Group effects only: number of consecutive outputs, starting with this one, driven by this effect.</description><min>1</min><max>)" N(NUM_OUTPUTS) R"(</max><default>1</default></int>
      <int size='1'><name>At power-up</name><default>0</default>
        <map>
          <relation><property>0</property><value>Off</value></relation>
          <relation><property>1</property><value>On</value></relation>
          <relation><property>2</property><value>Restore last state</value></relation>
        </map>
      </int>
      <int size='1'><name>Input switch</name><default>0</default>
        <map>
          <relation><property>0</property><value>Not used</value></relation>
          <relation><property>1</property><value>On/off switch, closed = on</value></relation>
          <relation><property>2</property><value>On/off switch, closed = off</value></relation>
          <relation><property>3</property><value>Pushbutton toggles on/off</value></relation>
        </map>
      </int>
      <eventid><name>Event: turn on</name></eventid>
      <eventid><name>Event: turn off</name></eventid>
      <int size='1'><name>Fast clock ON hour</name><description>0-23, 24 = not used</description><min>0</min><max>24</max><default>24</default></int>
      <int size='1'><name>Fast clock ON minute</name><min>0</min><max>59</max><default>0</default></int>
      <int size='1'><name>Fast clock OFF hour</name><description>0-23, 24 = not used</description><min>0</min><max>24</max><default>24</default></int>
      <int size='1'><name>Fast clock OFF minute</name><min>0</min><max>59</max><default>0</default></int>
    </group>
  )" CDIfooter;
}

// =====================================================================
//  EEPROM layout -- MUST match the CDI above
// =====================================================================
typedef struct {
    EVENT_SPACE_HEADER eventSpaceHeader;   // must be first
    char nodeName[20];
    char nodeDesc[24];
    uint8_t clockSelect;
    struct {
        char    desc[16];
        uint8_t effect;
        uint8_t brightness;
        uint8_t invert;
        uint8_t speed;
        uint8_t fade;
        uint8_t groupSize;
        uint8_t powerUp;
        uint8_t inputMode;
        EventID onEvent;
        EventID offEvent;
        uint8_t onHour, onMinute, offHour, offMinute;
    } outputs[NUM_OUTPUTS];
} MemStruct;

// Kept at the very end of the emulated EEPROM, outside the LCC config space:
//  * layout marker: detects a change of PCA9685_COUNT (the settings layout
//    changes with it, so the node must reset to factory defaults)
//  * last on/off state of every output, for "Restore last state"
#define LAYOUT_EEPROM_ADDR (EEPROMSIZE - 12)  // 4 bytes
#define STATE_EEPROM_ADDR  (EEPROMSIZE - 8)   // 4-byte mask + 4-byte check
#define LAYOUT_MARKER      (0x4C460200UL | NUM_OUTPUTS)   // 'L','F', layout v2 (adds Invert), outputs
// The CDI describes 4+20+24+1 bytes, then 44 bytes per light. If you edit
// either the CDI or MemStruct, keep them in step or JMRI shows wrong values.
static_assert(offsetof(MemStruct, outputs) == 4 + 20 + 24 + 1 &&
              sizeof(((MemStruct *)0)->outputs[0]) == 44,
              "MemStruct no longer matches the CDI layout");
static_assert(sizeof(MemStruct) + 16 < LAYOUT_EEPROM_ADDR, "MemStruct too big: raise EEPROMSIZE in platformio.ini");

extern "C" {
    #define REG_OUT(i) CEID(outputs[i].onEvent), CEID(outputs[i].offEvent)
    const EIDTab eidtab[NUM_EVENT] PROGMEM = {
        REG_OUT(0),  REG_OUT(1),  REG_OUT(2),  REG_OUT(3),
        REG_OUT(4),  REG_OUT(5),  REG_OUT(6),  REG_OUT(7),
        REG_OUT(8),  REG_OUT(9),  REG_OUT(10), REG_OUT(11),
        REG_OUT(12), REG_OUT(13), REG_OUT(14), REG_OUT(15),
    #if NUM_OUTPUTS > 16
        REG_OUT(16), REG_OUT(17), REG_OUT(18), REG_OUT(19),
        REG_OUT(20), REG_OUT(21), REG_OUT(22), REG_OUT(23),
        REG_OUT(24), REG_OUT(25), REG_OUT(26), REG_OUT(27),
        REG_OUT(28), REG_OUT(29), REG_OUT(30), REG_OUT(31),
    #endif
    };
    // SNIP: version, manufacturer, model, hardware version, software version
    extern const char SNII_const_data[] PROGMEM =
        "\001" MANU "\000" MODEL "\000" HWVERSION "\000" SWVERSION;
}

uint8_t protocolIdentValue[6] = {
    pSimple | pDatagram | pMemConfig | pPCEvents,
    pACDI | pSNIP | pCDI,
    0, 0, 0, 0
};

// =====================================================================
//  Application state
// =====================================================================
enum { IN_NONE = 0, IN_SWITCH_ON = 1, IN_SWITCH_OFF = 2, IN_PUSH_TOGGLE = 3 };

static FastClock fclock;
static uint8_t   inputMode[NUM_OUTPUTS];
static uint32_t  stateMask;              // commanded on/off, bit per output
static bool      stateDirty;
static uint32_t  stateChangedAt;
static bool      pcaOk, canOk;
static void      scheduleCommit();         // defined after OpenLCBMid.h

#define RD(field) NODECONFIG.read(EEADDR(field))

static void setLight(uint8_t ch, bool on) {
    if (ch >= NUM_OUTPUTS) return;
    Fx::setActive(ch, on);
    uint32_t bit = 1UL << ch;
    uint32_t m = on ? (stateMask | bit) : (stateMask & ~bit);
    if (m != stateMask) { stateMask = m; stateDirty = true; stateChangedAt = millis(); }
}

static void saveState(bool force) {
    // write at most every 5 s to spare the EEPROM
    if (!stateDirty || (!force && millis() - stateChangedAt < 5000)) return;
    EEPROM.put(STATE_EEPROM_ADDR, stateMask);
    EEPROM.put(STATE_EEPROM_ADDR + 4, (uint32_t)~stateMask);
    stateDirty = false;
    scheduleCommit();
}

static uint32_t loadSavedState() {
    uint32_t m, chk;
    EEPROM.get(STATE_EEPROM_ADDR, m);
    EEPROM.get(STATE_EEPROM_ADDR + 4, chk);
    return (uint32_t)~chk == m ? m : 0;
}

// Read every output's settings from EEPROM into the effects engine.
static void loadConfig() {
    uint32_t invertMask = 0;
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        OutputConfig c;
        c.effect     = RD(outputs[i].effect);
        c.brightness = RD(outputs[i].brightness);
        c.speed      = RD(outputs[i].speed);
        c.fade       = RD(outputs[i].fade);
        c.groupSize  = RD(outputs[i].groupSize);
        if (c.effect >= FX_COUNT) c.effect = FX_OFF;
        if (c.brightness > 100)   c.brightness = 100;
        c.speed = constrain(c.speed, 1, 10);
        if (c.fade > 50)          c.fade = 50;
        c.groupSize = constrain(c.groupSize, 1, NUM_OUTPUTS);
        Fx::setConfig(i, c);
        inputMode[i] = RD(outputs[i].inputMode);
        if (RD(outputs[i].invert) == 1) invertMask |= 1UL << i;
    }
    Pca9685::setInvertMask(invertMask);
    Fx::rebuildGroups();
    fclock.select(RD(clockSelect));
}

// ---------------------------------------------------------------------
//  Fast clock
// ---------------------------------------------------------------------
static uint16_t clockSetting(uint8_t hour, uint8_t minute) {
    return (hour < 24 && minute < 60) ? hour * 60 + minute : 0xFFFF;
}

static void applyClock(bool jumped) {
    uint16_t t = fclock.minuteOfDay();
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        uint16_t on  = clockSetting(RD(outputs[i].onHour),  RD(outputs[i].onMinute));
        uint16_t off = clockSetting(RD(outputs[i].offHour), RD(outputs[i].offMinute));
        if (!jumped) {                                   // clock ticked forward one minute
            if (t == on)  setLight(i, true);
            if (t == off) setLight(i, false);
        } else if (on != 0xFFFF && off != 0xFFFF && on != off) {
            // clock was set or jumped: work out where we are in the on-window
            bool inWindow = (on < off) ? (t >= on && t < off) : (t >= on || t < off);
            setLight(i, inWindow);
        }
    }
}

static void announceClockConsumer();   // defined after OpenLCBMid.h (needs clink/txBuffer)

// ---------------------------------------------------------------------
//  Local inputs
// ---------------------------------------------------------------------
static void processInputs() {
    static bool     first = true;
    static uint32_t prev;
    uint32_t closed;
    if (!Inputs::poll(closed)) return;
    uint32_t changed = first ? 0xFFFFFFFFUL : (closed ^ prev);
    for (uint8_t i = 0; i < NUM_OUTPUTS && i < Inputs::count(); i++) {
        uint32_t bit = 1UL << i;
        if (!(changed & bit)) continue;
        bool isClosed = closed & bit;
        switch (inputMode[i]) {
            case IN_SWITCH_ON:   setLight(i, isClosed);  break;
            case IN_SWITCH_OFF:  setLight(i, !isClosed); break;
            case IN_PUSH_TOGGLE: if (isClosed && !first) setLight(i, !Fx::isActive(i)); break;
            default: break;
        }
    }
    prev = closed;
    first = false;
}

// ---------------------------------------------------------------------
//  Status LED
// ---------------------------------------------------------------------
static void statusLed(bool activity) {
#if STATUS_LED_PIN >= 0
    static uint32_t flashUntil;
    uint32_t now = millis();
    if (activity) flashUntil = now + 30;
    bool on;
    if (!lccTransportOk() || !pcaOk) on = (now / 100) & 1;         // fault: rapid blink
    else if (now < flashUntil)   on = false;                       // traffic: flicker off
    else                         on = (now % 2000) < 1000;         // heartbeat
    digitalWrite(STATUS_LED_PIN, on);
#else
    (void)activity;
#endif
}

// Write a zero-padded string into a fixed-size config field.
static void writeString(uint16_t addr, const char *s, uint8_t size) {
    for (uint8_t i = 0; i < size; i++) {
        NODECONFIG.write(addr + i, *s);
        if (*s) s++;
    }
}

// =====================================================================
//  Callbacks required by OpenLCB_Single_Thread
// =====================================================================
// A consumed event arrived: index into eidtab[] (2 per output).
void pceCallback(uint16_t index) {
    setLight(index / 2, (index & 1) == 0);
}

// Factory reset or "clear everything": write default settings.
void userInitAll() {
    writeString(EEADDR(nodeName), "LightFX16", 20);
    writeString(EEADDR(nodeDesc), "", 24);
    NODECONFIG.write(EEADDR(clockSelect), 1);
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        writeString(EEADDR(outputs[i].desc), "", 16);
        NODECONFIG.write(EEADDR(outputs[i].effect), FX_STEADY);
        NODECONFIG.write(EEADDR(outputs[i].brightness), 100);
        NODECONFIG.write(EEADDR(outputs[i].invert), 0);
        NODECONFIG.write(EEADDR(outputs[i].speed), 5);
        NODECONFIG.write(EEADDR(outputs[i].fade), 2);
        NODECONFIG.write(EEADDR(outputs[i].groupSize), 1);
        NODECONFIG.write(EEADDR(outputs[i].powerUp), 0);
        NODECONFIG.write(EEADDR(outputs[i].inputMode), IN_NONE);
        NODECONFIG.write(EEADDR(outputs[i].onHour), 24);
        NODECONFIG.write(EEADDR(outputs[i].onMinute), 0);
        NODECONFIG.write(EEADDR(outputs[i].offHour), 24);
        NODECONFIG.write(EEADDR(outputs[i].offMinute), 0);
    }
}

// JMRI "Update Complete" / "Reboot": event IDs are re-read at restart.
void userSoftReset() { saveState(true); EEPROM.commit(); REBOOT; }
void userHardReset() { saveState(true); EEPROM.commit(); REBOOT; }

// A configuration tool wrote to our memory: apply immediately.
void userConfigWritten(uint32_t address, uint16_t length, uint16_t func) {
    (void)address; (void)length; (void)func;
    uint8_t oldClock = fclock.selected();
    loadConfig();
    scheduleCommit();     // ESP32 EEPROM lives in RAM until committed to flash
    if (fclock.selected() != oldClock) announceClockConsumer();
}

NodeID nodeid(NODE_ADDRESS);
#include "OpenLCBMid.h"      // library housekeeping; must follow the callbacks above

#if LCC_TRANSPORT == LCC_TRANSPORT_WIFI
// LinkControl::restart() (re-run alias reservation + Initialization Complete)
// is protected in the library; reach it through a derived-class accessor.
struct LinkRestarter : LinkControl {
    static void kick(LinkControl &l) {
        void (LinkControl::*fn)() = &LinkRestarter::restart;   // legal: named via the derived class
        (l.*fn)();
    }
};
#endif

// The ESP32's "EEPROM" is a RAM copy of a flash area. The library only
// commits it on JMRI's "Update Complete", so also commit a couple of
// seconds after the last change of any kind.
static void scheduleCommit() { setEepromDirty(); }
static void serviceCommit() {
    if (eepromDirty && millis() - eepromupdatedue > 2000) {
        EEPROM.commit();
        eepromDirty = false;
    }
}

// Tell the clock generator we want its time events (a Consumer Range
// Identified covering xx.xx.xx.xx.xx.xx.00.00 - FF.FF of our clock).
static void announceClockConsumer() {
    if (!fclock.selected() || !clink.linkInitialized()) return;
    EventID range;
    fclock.clockPrefix(range.val);
    range.val[6] = 0xFF;
    range.val[7] = 0xFF;
    txBuffer.setConsumerIdentifyRange(&range, &range);   // MTI 0x4A4 = Consumer Range Identified
    txBuffer.net->write(200);
}


// =====================================================================
void setup() {
#if PCA9685_OE_PIN >= 0
    pinMode(PCA9685_OE_PIN, OUTPUT);
    digitalWrite(PCA9685_OE_PIN, HIGH);          // outputs disabled until configured
#endif
#if STATUS_LED_PIN >= 0
    pinMode(STATUS_LED_PIN, OUTPUT);
#endif
#ifdef DEBUG_SERIAL
    Serial.begin(115200);
    Serial.println(F("\nLccLightFX16 (ESP32) " SWVERSION));
#endif

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
    static const uint8_t pcaAddrs[2] = { PCA9685_ADDR_1, PCA9685_ADDR_2 };
    uint8_t pcaFound = Pca9685::begin(pcaAddrs, PCA9685_COUNT, LED_COMMON_ANODE, PCA9685_PRESCALE);
    pcaOk = (pcaFound == (1 << PCA9685_COUNT) - 1);          // every configured board answered

    Fx::begin((uint16_t)esp_random());
    Olcb_init(nodeid, RESET_TO_FACTORY_DEFAULTS);   // starts CAN, loads/initialises EEPROM
    canOk = lccTransportOk();

    // Settings layout changed (different board count)? Reset to defaults once.
    uint32_t marker;
    EEPROM.get(LAYOUT_EEPROM_ADDR, marker);
    if (marker != LAYOUT_MARKER) {
#ifdef DEBUG_SERIAL
        Serial.println(F("Settings layout changed or blank: resetting to factory defaults"));
        Serial.flush();
#endif
        EEPROM.put(LAYOUT_EEPROM_ADDR, (uint32_t)LAYOUT_MARKER);
        EEPROM.put(STATE_EEPROM_ADDR, (uint32_t)0);
        EEPROM.put(STATE_EEPROM_ADDR + 4, (uint32_t)0xFFFFFFFFUL);
        OpenLcb.forceFactoryReset();         // applied by the library on the next boot
        EEPROM.commit();
        REBOOT;
    }

    loadConfig();

    // power-up states
    uint32_t saved = loadSavedState();
    for (uint8_t i = 0; i < NUM_OUTPUTS; i++) {
        uint8_t p = RD(outputs[i].powerUp);
        setLight(i, p == 1 || (p == 2 && (saved & (1UL << i))));
    }
    stateDirty = false;

    Inputs::begin();                              // switch positions override power-up state

    // Write a first frame (inverted outputs need their "dark" level) before
    // enabling the PCA9685 outputs, so nothing flashes at power-up.
    while (!Fx::tick()) delay(1);
    Pca9685::update(Fx::pwm());
#if PCA9685_OE_PIN >= 0
    digitalWrite(PCA9685_OE_PIN, LOW);
#endif

#ifdef DEBUG_SERIAL
    for (uint8_t b = 0; b < PCA9685_COUNT; b++) {
        Serial.printf("PCA9685 #%u at 0x%02X: %s\n", b + 1, pcaAddrs[b],
                      (pcaFound & (1 << b)) ? "ok" : "NOT FOUND");
    }
    Serial.print(F("Light outputs: ")); Serial.println(NUM_OUTPUTS);
    Serial.print(F("LCC via ")); Serial.println(lccTransportName());
#if LCC_USES_CAN
    Serial.print(F("CAN (TWAI) ")); Serial.println(lccCanOk ? F("ok") : F("FAILED to start"));
#endif
#if LCC_USES_WIFI
    Serial.printf("WiFi: joining \"%s\", hub %s:%u\n", WIFI_SSID,
                  strlen(LCC_HUB_HOST) ? LCC_HUB_HOST : "(auto-discover)", LCC_HUB_PORT);
#endif
    Serial.print(F("Inputs: ")); Serial.println(Inputs::count());
    Serial.print(F("Config bytes: ")); Serial.println(sizeof(MemStruct));
    Serial.print(F("Node ID: "));
    for (uint8_t i = 0; i < 6; i++) { Serial.printf("%02X%s", nodeid.val[i], i < 5 ? "." : "\n"); }
#endif
}

void loop() {
    static bool linkWasUp = false;

    lccTransportService();                        // CAN bus-off recovery
#if LCC_TRANSPORT == LCC_TRANSPORT_WIFI
    if (lccHubReconnected()) LinkRestarter::kick(clink);   // new hub connection: announce ourselves again
#else
    lccHubReconnected();                          // (bridge: CAN side keeps its alias)
#endif
    bool rx = Olcb_process();                     // LCC protocol handling; calls pceCallback()

    if (rx) {
        if (rxBuffer.isPCEventReport()) {
            EventID e;
            rxBuffer.getEventID(&e);
            fclock.handleEvent(e.val);
        } else if (rxBuffer.isIdentifyEvents()) {
            announceClockConsumer();
        } else if (rxBuffer.isIdentifyConsumers() && fclock.selected()) {
            EventID e;
            uint8_t p[6];
            rxBuffer.getEventID(&e);
            fclock.clockPrefix(p);
            if (memcmp(e.val, p, 6) == 0) announceClockConsumer();
        }
    }
    bool linkUp = clink.linkInitialized();
    if (linkUp && !linkWasUp) announceClockConsumer();
    linkWasUp = linkUp;

    bool jumped;
    if (fclock.update(jumped)) applyClock(jumped);

    processInputs();

    if (Fx::tick()) Pca9685::update(Fx::pwm());

    saveState(false);
    serviceCommit();
    statusLed(rx);
}
