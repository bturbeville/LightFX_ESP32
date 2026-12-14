# LccLightFX16 (ESP32)

A 16- or 32-output LCC lighting-effects node for model railroads, modelled on
the feature set of the Logic Rail Technologies Light EFX-16. It uses an
ESP32-WROOM-32 DevKit and one or two PCA9685 16-channel PWM LED drivers, and
connects to LCC over a CAN bus (SN65HVD230 transceiver), over WiFi to an LCC
hub, or both. Everything is configured over LCC from JMRI.

This is an independent DIY project, not a Logic Rail product or a clone of its
firmware; the effects are original implementations of the kinds of effects
that board offers.

## Features

- 16 outputs per PCA9685 board, one or two boards (16 or 32 lights). Each has
  its own effect, output inversion, brightness (0-100 %, gamma corrected),
  speed (1-10), fade-in/out time and power-up state (off / on / restore last).
- 33 effects, including 11 "group" effects that drive several consecutive
  outputs together (traffic signals, crossing flashers, chases and so on).
- Each light can be turned on and off by:
  - its own pair of LCC events (on / off),
  - an LCC fast-clock on time and off time,
  - an optional local switch or pushbutton.
- Local switches: 16 inputs per MCP23017 I2C board, up to two boards
  (auto-detected), or up to 15 ESP32 GPIO pins.
- LCC over CAN, over WiFi to an LCC hub, or both at once, with the node also
  bridging the CAN bus to the hub.
- Automatic CAN bus-off recovery and WiFi/hub reconnection, status LED, serial
  diagnostics.

## Building

Open the folder in VS Code with the PlatformIO extension, or on the command
line run `pio run -t upload`, then `pio device monitor`.

Dependencies are downloaded automatically (the OpenLCB_Single_Thread library,
pinned to a tested commit). The project uses PlatformIO's `espressif32` 6.9+
platform (Arduino-ESP32 core 2.0.17).

**Before building, edit `include/config.h`:**

1. **Node ID** (`NODE_ADDRESS`): every LCC node needs a globally unique ID.
   Get your own free range from the OpenLCB registry
   (https://registry.openlcb.org/uniqueidranges). The default is the library's
   example range and is only safe for bench testing.
2. **Board count** (`PCA9685_COUNT`): 1 for 16 lights, 2 for 32 lights. The
   default is 2.
3. **Connection** (`LCC_TRANSPORT`): CAN, WiFi or both. See
   "Connecting over WiFi" below.
4. **Pins**, **LED wiring** (`LED_COMMON_ANODE`) and **input type**
   (`INPUT_SOURCE`) if yours differ from the defaults below.

On first boot the node detects its blank settings memory, loads factory
defaults and restarts once: every light is set to Steady on, and each light
gets its own unique on/off event IDs.

The settings layout depends on the number of lights and on the firmware
version. If you later change `PCA9685_COUNT`, or install a firmware version
whose layout differs, the node detects it on the next boot and resets to
factory defaults, with new event IDs, rather than misreading the old settings.
Note your settings before changing either. (Version 1.4.0, which added *Invert
output*, is such a change.)

## Wiring

| Module | Pin | ESP32 |
|---|---|---|
| SN65HVD230 | 3V3 / GND | 3V3 / GND |
| | CTX (TX / D) | GPIO 5 |
| | CRX (RX / R) | GPIO 4 |
| | CANH / CANL | LCC bus |
| PCA9685 #1 (lights 1-16) | VCC / GND | 3V3 / GND |
| | SDA / SCL | GPIO 21 / GPIO 22 |
| | OE | GPIO 32 (optional; keeps LEDs dark while booting) |
| | V+ | LED supply, e.g. 5 V (not from the ESP32) |
| | Address jumpers | all open (0x40) |
| PCA9685 #2 (lights 17-32) | all pins | same as board 1 (VCC, GND, SDA, SCL, OE, V+ in parallel) |
| | Address jumpers | **A0 bridged (0x41)** |
| MCP23017 #1 (optional) | VDD / VSS | 3V3 / GND |
| | SDA / SCL | GPIO 21 / GPIO 22 |
| | A0, A1, A2 | GND (address 0x20) |
| | RESET | 3V3 |
| | GPA0-7 / GPB0-7 | switch to GND, lights 1-8 / 9-16 |
| MCP23017 #2 (optional) | as #1 | but **A0 to 3V3** (address 0x21); lights 17-32 |
| Status LED | | GPIO 2 (on-board LED on most DevKits) |

Everything runs at 3.3 V logic, so no level shifting is needed.

**Two PCA9685 boards.** Adafruit-style boards have power and I2C headers on
both ends, so the second board can plug straight onto the first. Each board
carries its own I2C pull-up resistors; two sets in parallel are fine. Tie both
OE pins to GPIO 32. Size the 5 V LED supply for all 32 LEDs; about 0.35 A at
10 mA each.

**LCC bus.** On the standard RJ45 connector, pin 1 is CAN_H, pin 2 is CAN_L and
pin 3 is CAN ground; the optional bus power is pin 8 (+) and pin 7 (−). Check
this against the LCC standard (S-9.7.1.1) for your cables.

**Termination.** Most blue SN65HVD230 boards have a 120 Ω termination resistor
fitted (often labelled R2). LCC buses are terminated only at the two ends, with
plug-in terminators, so remove that resistor unless this node is the last thing
on the bus.

**Power.** Feed 5 V to the DevKit's 5V/VIN pin. If you take power from the LCC
bus (nominally 12 V), use a small buck converter down to 5 V. Power the
PCA9685's V+ LED rail from the same 5 V supply, not from the ESP32's 3.3 V
regulator. Connect all grounds together.

**Inverted outputs.** Use the per-light *Invert output* setting (below) for
any output whose driver switches the opposite way. Wiring the PCA9685 OE pin
is recommended: without it, inverted outputs can flick on for a moment at
power-up before the first frame is written.

**LEDs.** Unlike the Light EFX-16, whose outputs are constant-current, every
LED here needs a series resistor. Adafruit-style PCA9685 boards already have
220 Ω resistors on each output.

- **`LED_COMMON_ANODE 0`** (default): LED anode to the output, cathode to
  ground. The chip *sources* current, about 10 mA maximum per output.
- **`LED_COMMON_ANODE 1`**: LED cathode to the output, anode to +V through a
  resistor. The chip *sinks* up to 25 mA per output; use this for brighter LEDs
  or LED strings.

For loads bigger than that, drive a logic-level MOSFET from the output.

## Connecting over WiFi

Set `LCC_TRANSPORT` in `config.h`:

| Mode | What it does | Hardware |
|---|---|---|
| `LCC_TRANSPORT_CAN` (default) | CAN bus only | SN65HVD230 |
| `LCC_TRANSPORT_WIFI` | Connects to an LCC hub over WiFi; no CAN bus at all | No transceiver needed |
| `LCC_TRANSPORT_CAN_WIFI` | On the CAN bus and bridges the whole bus to the hub, so JMRI on WiFi can reach every node on that bus | SN65HVD230 |

**Setup**

1. **WiFi details.** Put your network name and password in `config.h`, or
   better, in a new file `include/secrets.h`, which `.gitignore` keeps out of
   version control:

   ```c
   #define WIFI_SSID     "MyNetwork"
   #define WIFI_PASSWORD "MyPassword"
   ```

   The ESP32 supports 2.4 GHz networks only.
2. **Hub address.** Leave `LCC_HUB_HOST` as `""` to find the hub
   automatically. The node looks for a hub advertising itself on the network
   (mDNS service `_openlcb-can._tcp`, which JMRI's LCC hub advertises). If
   discovery doesn't work on your network, set the hub's IP address or name,
   for example `"192.168.1.50"`.
3. **The hub.** The node connects to TCP port 12021 using the GridConnect
   format, the standard used by JMRI's LCC hub and by other LCC hubs. In JMRI,
   start the LCC hub from the LCC menu of your LCC connection (the menu wording
   varies between JMRI versions).
4. **Several nodes** can connect to the same hub. Give each one its own
   `WIFI_HOSTNAME` as well as its own Node ID.

**Behaviour**

- The lights keep running while WiFi or the hub is down: networking runs as a
  separate task on the ESP32's other core. The node retries the hub every 5
  seconds.
- In WiFi-only mode, the node announces itself to the network again each time
  it connects to the hub, so JMRI sees it as soon as the link is up.
- In WiFi-only mode, the status LED blinks rapidly until the hub connection is
  up.

**⚠ Bridge mode: avoid loops.** If the CAN bus already reaches the same hub
another way, for example through a USB-LCC adapter feeding the same JMRI hub,
every frame will circulate forever. Use bridge mode only when this node is the
CAN bus's single link to the hub.

## Configuring in JMRI

1. Connect JMRI to the LCC bus with any LCC USB adapter. Open
   *LCC → Configure Nodes* and select *LightFX16*.
2. **Fast Clock** chooses which LCC clock the on/off times follow. The default
   is the default fast clock.
3. Each **Light** section has:

| Setting | Meaning |
|---|---|
| Description | Your label (16 characters) |
| Effect | See the list below |
| Brightness | 0-100 % |
| Invert output | Normal / Inverted. Flips the output signal (off becomes fully on, 20 % becomes 80 %) for inverting driver boards, relays, or an LED wired opposite to the board-wide `LED_COMMON_ANODE` setting |
| Speed | 1 = slowest, 5 = normal, 10 = fastest |
| Fade on/off time | 0-5.0 s, applied whenever the light is turned on or off |
| Group size | Group effects only: how many outputs, starting with this one, the effect uses. Groups may span both boards (for example lights 14-19) |
| At power-up | Off, On, or Restore last state |
| Input switch | Not used / on-off switch (closed = on) / on-off switch (closed = off) / pushbutton toggle |
| Event: turn on / turn off | The LCC events that control this light |
| Fast clock ON / OFF | Hour 0-23 (24 = not used) and minute |

- **Save and apply.** Settings take effect as soon as JMRI writes them, and are
  saved to flash two seconds later.
- **After changing event IDs**, use *More… → Update Complete* (or reboot the
  node) so its event table is rebuilt.
- **Group effects.** A group effect takes over the next outputs. For example,
  a traffic signal on Light 5 with Group size 3 uses Light 5 (green), Light 6
  (yellow) and Light 7 (red). The member lights then use only their own
  Brightness setting, so you can balance LED colours.
- **Fast-clock windows** can span midnight (for example on 19:30, off 06:00).
  If the clock is set or jumps, lights are switched to match the window they
  are now in.

## Effects

| # | Effect | # | Effect |
|---|---|---|---|
| 0 | Off (disabled) | 17 | Street lamp warm-up (~30 s) |
| 1 | Steady on | 18 | Neon sign |
| 2 | Blink | 19 | TV |
| 3 | Blink, opposite phase | 20 | Fusee / flare |
| 4 | Strobe | 21 | Emergency quad flash |
| 5 | Double strobe | 22 | Group: chase |
| 6 | Fire | 23 | Group: alternating flasher |
| 7 | Gas lamp / candle | 24 | Group: traffic signal (G, Y, R) |
| 8 | Fluorescent tube starting | 25 | Group: intersection (G, Y, R, G, Y, R) |
| 9 | Fluorescent tube, bad starter | 26 | Group: emergency left/right |
| 10 | Arc welder | 27 | Group: TV (multi-LED / RGB) |
| 11 | Photographer flash | 28 | Group: random building lights |
| 12 | Rotary beacon | 29 | Group: marquee chase |
| 13 | Pulse / breathe | 30 | Group: scanner |
| 14 | Tower obstruction beacon | 31 | Group: runway strobes |
| 15 | Random on/off (room light) | 32 | Group: sequential turn-on |
| 16 | Lightning | | |

**Crossing flasher.** Either put "Group: alternating flasher" on one light with
Group size 2, or put Blink on one light and "Blink, opposite phase" on another
and give both the same on/off events.

## Status LED

| Pattern | Meaning |
|---|---|
| 1 s on / 1 s off | Running normally |
| Brief flicker off | LCC traffic received |
| Rapid blinking | CAN controller did not start, WiFi-only node not connected to the hub, or a configured PCA9685 did not answer |

Check the serial monitor at 115200 baud for details.

## Files

| File | Contents |
|---|---|
| `include/config.h` | Your hardware settings |
| `src/main.cpp` | LCC node: CDI (what JMRI shows), settings layout, event handling, fast clock, inputs |
| `include/LccTransport.h` | How the node reaches LCC: TWAI CAN driver, WiFi/GridConnect hub client and bridge |
| `src/effects.cpp` | Effects engine, 100 frames per second |
| `src/pca9685.cpp` | PCA9685 driver for one or two boards; only changed channels are sent |
| `src/inputs.cpp` | Debounced switch inputs |
| `src/fastclock.cpp` | LCC Broadcast Time consumer with local time-keeping |

**Adding an effect.** Add it to the end of `EffectId` in `effects.h`, write it
in `runEffect()` in `effects.cpp`, and add a matching `<relation>` line to the
Effect map in `main.cpp`. Never renumber existing effects: the numbers are
stored in each node's settings.
