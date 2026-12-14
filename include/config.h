// =====================================================================
//  config.h  --  hardware and node settings for LccLightFX16 (ESP32)
//  Edit this file to match your hardware before building.
// =====================================================================
#pragma once

// ---------------------------------------------------------------------
//  LCC Node ID  (6 bytes)  *** YOU MUST CHANGE THIS ***
//  Every LCC node on a layout needs a globally unique Node ID. Get your
//  own free range from the OpenLCB unique-ID registry
//  (https://registry.openlcb.org/uniqueidranges) and give every board you
//  build a different last byte. The value below is the "DIY example"
//  range from the OpenLCB library examples: bench testing only.
// ---------------------------------------------------------------------
#define NODE_ADDRESS  2, 1, 13, 0x12, 0x30, 0x03

// Node identity reported to JMRI / other configuration tools (SNIP)
#define MANU       "WBRR"
#define MODEL      "LightFX16-ESP32"
#define HWVERSION  "1.0"
#define SWVERSION  "1.4.0"

// ---------------------------------------------------------------------
//  How the node connects to LCC
//    LCC_TRANSPORT_CAN       CAN bus via the SN65HVD230 (no WiFi)
//    LCC_TRANSPORT_WIFI      WiFi to an LCC hub only (no CAN hardware needed)
//    LCC_TRANSPORT_CAN_WIFI  on the CAN bus AND bridging that bus to the hub
//  !! Bridge mode: make sure the CAN bus has no OTHER path to the same hub
//  (e.g. a USB-LCC adapter feeding the same JMRI hub), or frames will loop.
// ---------------------------------------------------------------------
#define LCC_TRANSPORT_CAN       1
#define LCC_TRANSPORT_WIFI      2
#define LCC_TRANSPORT_CAN_WIFI  3
#define LCC_TRANSPORT           LCC_TRANSPORT_WIFI

// ---------------------------------------------------------------------
//  WiFi and LCC hub (used by the WIFI and CAN_WIFI modes)
//  Tip: put your WiFi details in include/secrets.h instead (same #defines);
//  it is listed in .gitignore so it won't end up in version control.
// ---------------------------------------------------------------------
#if __has_include("secrets.h")
  #include "secrets.h"
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID       "WBRR"
#endif
#ifndef WIFI_PASSWORD
  #define WIFI_PASSWORD   "WooWooChooChoo"
#endif
#define WIFI_HOSTNAME     "lightfx16"        // name on your network (lightfx16.local)
// Hub address: "" = find it automatically (mDNS, "_openlcb-can._tcp",
// which JMRI's LCC Hub advertises). Or give an IP / name, e.g.
// "192.168.1.50" or "jmri-pc.local".
#define LCC_HUB_HOST      "rpi-jmri.casaturbeville.com"
#define LCC_HUB_PORT      12021              // standard LCC GridConnect TCP port

// ---------------------------------------------------------------------
//  CAN bus: ESP32 built-in controller (TWAI) + SN65HVD230 transceiver
//    ESP32 CAN_TX_PIN -> SN65HVD230 CTX  (may be labelled TX or D)
//    ESP32 CAN_RX_PIN <- SN65HVD230 CRX  (may be labelled RX or R)
// ---------------------------------------------------------------------
#define CAN_TX_PIN        5
#define CAN_RX_PIN        4
#define CAN_RX_QUEUE      32      // frames buffered by the driver
#define CAN_TX_QUEUE      16

// ---------------------------------------------------------------------
//  I2C bus (PCA9685 and optional MCP23017)
// ---------------------------------------------------------------------
#define I2C_SDA_PIN       21
#define I2C_SCL_PIN       22
#define I2C_CLOCK_HZ      400000

// ---------------------------------------------------------------------
//  PCA9685 16-channel PWM LED drivers
//  1 board = 16 lights, 2 boards = 32 lights (lights 1-16 on board 1,
//  17-32 on board 2). Give board 2 a different address by bridging its
//  A0 solder jumper (-> 0x41).
//  NOTE: changing the board count changes the settings layout, so the
//  node resets itself to factory defaults (and new event IDs) on the
//  first boot after the change.
// ---------------------------------------------------------------------
#define PCA9685_COUNT     2       // 1 or 2
#define PCA9685_ADDR_1    0x40    // board 1: all address jumpers open
#define PCA9685_ADDR_2    0x41    // board 2: A0 jumper bridged
#define PCA9685_OE_PIN    32      // /OE of ALL boards: keeps LEDs dark during boot. -1 = not wired
// LED wiring:
//   0 = LED anode to the PCA9685 output (through a resistor), cathode to GND
//       (Adafruit-style breakout boards; output SOURCES current, max ~10 mA)
//   1 = LED cathode to the PCA9685 output, anode to +V through a resistor
//       (output SINKS current, max 25 mA per pin; recommended for brighter LEDs)
#define LED_COMMON_ANODE  1
// PWM refresh: 25 MHz / (4096 * (PRESCALE + 1)). 3 -> ~1526 Hz (no flicker on video)
#define PCA9685_PRESCALE  3

// ---------------------------------------------------------------------
//  Optional local input switches (like the Light EFX-16 input board)
//    INPUTS_NONE        no inputs
//    INPUTS_MCP23017    16 switches per MCP23017 (GPA0-7 = lights 1-8,
//                       GPB0-7 = lights 9-16; a second MCP23017 at
//                       MCP23017_ADDR_2 covers lights 17-32). Auto-detected:
//                       boards that don't answer are simply skipped.
//    INPUTS_DIRECT_PINS switches wired straight to ESP32 GPIOs (list below)
//  Switches connect the input to GND.
// ---------------------------------------------------------------------
#define INPUTS_NONE        0
#define INPUTS_MCP23017    1
#define INPUTS_DIRECT_PINS 2
#define INPUT_SOURCE       INPUTS_NONE
#define MCP23017_ADDR_1    0x20   // A0-A2 to GND
#define MCP23017_ADDR_2    0x21   // A0 to 3.3 V, A1-A2 to GND
// INPUTS_DIRECT_PINS: input n controls light n. GPIO 34, 35, 36 and 39
// have NO internal pull-up: add a 10k resistor from each to 3.3 V.
// Avoid strapping pins 0, 2, 12, 15 and flash pins 6-11.
#define DIRECT_INPUT_PINS  { 13, 14, 16, 17, 18, 19, 23, 25, 26, 27, 33, 34, 35, 36, 39 }

// ---------------------------------------------------------------------
//  Status LED (GPIO 2 is the blue on-board LED on most DevKit boards).
//  Slow heartbeat = running, flicker = CAN traffic,
//  rapid blinking = CAN or PCA9685 problem. -1 = none.
// ---------------------------------------------------------------------
#define STATUS_LED_PIN     2

// ---------------------------------------------------------------------
//  Derived values -- do not edit
// ---------------------------------------------------------------------
#if PCA9685_COUNT == 1
  #define NUM_OUTPUTS 16
#elif PCA9685_COUNT == 2
  #define NUM_OUTPUTS 32          // literal: it is also written into the CDI XML
#else
  #error "PCA9685_COUNT must be 1 or 2"
#endif

// Status messages on the USB serial port at 115200 baud (comment out to disable)
#define DEBUG_SERIAL
