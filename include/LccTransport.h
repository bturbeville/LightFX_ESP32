// =====================================================================
//  LccTransport.h  --  how this node reaches the LCC network
//
//  Replaces the OpenLCB library's CAN driver. Three modes (config.h):
//
//   LCC_TRANSPORT_CAN       ESP32 TWAI controller + SN65HVD230 transceiver
//   LCC_TRANSPORT_WIFI      TCP connection to an LCC hub (e.g. JMRI's
//                           "LCC Hub") using the GridConnect frame format,
//                           no CAN hardware needed
//   LCC_TRANSPORT_CAN_WIFI  both: the node sits on the CAN bus AND bridges
//                           that whole bus to the hub, so every node on the
//                           CAN segment is reachable over WiFi
//
//  WiFi runs in its own FreeRTOS task on core 0 (the sketch runs on core 1),
//  talking to the main loop through queues. Connecting, reconnecting and
//  hub discovery therefore never stall the lighting effects.
//
//  Include BEFORE processCAN.h (it defines NOCAN and OlcbCanClass), and from
//  exactly one .cpp file (main.cpp).
// =====================================================================
#pragma once

#include <Arduino.h>
#include "OlcbCan.h"
#include "config.h"

#define NOCAN

#define LCC_USES_CAN  (LCC_TRANSPORT == LCC_TRANSPORT_CAN  || LCC_TRANSPORT == LCC_TRANSPORT_CAN_WIFI)
#define LCC_USES_WIFI (LCC_TRANSPORT == LCC_TRANSPORT_WIFI || LCC_TRANSPORT == LCC_TRANSPORT_CAN_WIFI)
#define LCC_BRIDGE    (LCC_TRANSPORT == LCC_TRANSPORT_CAN_WIFI)

#if !LCC_USES_CAN && !LCC_USES_WIFI
  #error "Set LCC_TRANSPORT in config.h"
#endif

struct LccFrame {
    uint32_t id;          // 29-bit CAN identifier
    uint8_t  len;
    uint8_t  data[8];
};

// =====================================================================
//  CAN (TWAI)
// =====================================================================
#if LCC_USES_CAN
#include "driver/twai.h"

static bool lccCanOk = false;

namespace LccCanHw {
    static bool begin() {
        twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
            (gpio_num_t)CAN_TX_PIN, (gpio_num_t)CAN_RX_PIN, TWAI_MODE_NORMAL);
        g.rx_queue_len   = CAN_RX_QUEUE;
        g.tx_queue_len   = LCC_BRIDGE ? CAN_TX_QUEUE * 2 : CAN_TX_QUEUE;
        g.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;
        twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();   // LCC: 125 kbit/s
        twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
        return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
    }
    static bool rx(LccFrame &fr) {
        twai_message_t m;
        if (twai_receive(&m, 0) != ESP_OK) return false;
        if (!m.extd || m.rtr) return false;                    // LCC: 29-bit data frames only
        fr.id  = m.identifier;
        fr.len = m.data_length_code > 8 ? 8 : m.data_length_code;
        memcpy(fr.data, m.data, fr.len);
        return true;
    }
    static bool tx(const LccFrame &fr, long timeoutMs) {
        twai_message_t m = {};
        m.extd = 1;
        m.identifier = fr.id;
        m.data_length_code = fr.len;
        memcpy(m.data, fr.data, fr.len);
        return twai_transmit(&m, timeoutMs > 0 ? pdMS_TO_TICKS(timeoutMs) : 0) == ESP_OK;
    }
    static void service() {                                   // bus-off recovery
        if (!lccCanOk) return;
        uint32_t alerts;
        if (twai_read_alerts(&alerts, 0) != ESP_OK) return;
        if (alerts & TWAI_ALERT_BUS_OFF)       twai_initiate_recovery();
        if (alerts & TWAI_ALERT_BUS_RECOVERED) twai_start();
    }
}
#endif

// =====================================================================
//  WiFi + TCP GridConnect  (":X195B4123N0102030405060708;")
// =====================================================================
#if LCC_USES_WIFI
#include <WiFi.h>
#include <ESPmDNS.h>
#include "freertos/queue.h"

static volatile bool lccHubConnected    = false;
static volatile bool lccHubJustConnected = false;
static QueueHandle_t lccWifiRxQ, lccWifiTxQ;

namespace LccWifi {

    static int hexVal(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        return -1;
    }

    // Parse one GridConnect frame body (the text between ':' and ';').
    static bool parse(const char *s, uint8_t n, LccFrame &fr) {
        if (n < 2 || (s[0] != 'X' && s[0] != 'x')) return false;   // extended frames only
        uint8_t p = 1;
        uint32_t id = 0;
        int digits = 0, h;
        while (p < n && (h = hexVal(s[p])) >= 0 && digits < 8) { id = (id << 4) | h; p++; digits++; }
        if (digits == 0 || p >= n || (s[p] != 'N' && s[p] != 'n')) return false;   // 'R' = remote: ignore
        p++;
        uint8_t len = 0;
        while (p < n) {                                   // data: pairs of hex digits
            if (p + 1 >= n || len >= 8) return false;
            int hi = hexVal(s[p]), lo = hexVal(s[p + 1]);
            if (hi < 0 || lo < 0) return false;
            fr.data[len++] = (hi << 4) | lo;
            p += 2;
        }
        fr.id = id & 0x1FFFFFFF;
        fr.len = len;
        return true;
    }

    static uint8_t format(const LccFrame &fr, char *out) {
        static const char hx[] = "0123456789ABCDEF";
        uint8_t p = 0;
        out[p++] = ':'; out[p++] = 'X';
        for (int s = 28; s >= 0; s -= 4) out[p++] = hx[(fr.id >> s) & 0xF];
        out[p++] = 'N';
        for (uint8_t i = 0; i < fr.len; i++) { out[p++] = hx[fr.data[i] >> 4]; out[p++] = hx[fr.data[i] & 0xF]; }
        out[p++] = ';';
        return p;
    }

    static bool connectHub(WiFiClient &client) {
        if (strlen(LCC_HUB_HOST) > 0) {
            return client.connect(LCC_HUB_HOST, LCC_HUB_PORT, 3000);
        }
        // No address given: look for a hub advertising _openlcb-can._tcp (JMRI does)
        int n = MDNS.queryService("openlcb-can", "tcp");
        for (int i = 0; i < n; i++) {
#ifdef DEBUG_SERIAL
            Serial.printf("[wifi] found hub %s at %s:%u\n", MDNS.hostname(i).c_str(),
                          MDNS.IP(i).toString().c_str(), MDNS.port(i));
#endif
            if (client.connect(MDNS.IP(i), MDNS.port(i), 3000)) return true;
        }
        return false;
    }

    static void task(void *) {
        WiFiClient client;
        char     line[48];
        uint8_t  n = 0;
        bool     inFrame = false;
        uint32_t lastTry = 0;
        bool     wifiWasUp = false;
        char     txBuf[512];

        for (;;) {
            // ---- WiFi link ----------------------------------------
            if (WiFi.status() != WL_CONNECTED) {
                if (wifiWasUp) {
#ifdef DEBUG_SERIAL
                    Serial.println(F("[wifi] WiFi lost, reconnecting"));
#endif
                    wifiWasUp = false;
                }
                if (lccHubConnected) { lccHubConnected = false; client.stop(); }
                xQueueReset(lccWifiTxQ);                        // nobody to send to
                vTaskDelay(pdMS_TO_TICKS(250));
                continue;
            }
            if (!wifiWasUp) {
                wifiWasUp = true;
                MDNS.end();
                MDNS.begin(WiFi.getHostname());
#ifdef DEBUG_SERIAL
                Serial.printf("[wifi] connected to %s, IP %s\n", WIFI_SSID, WiFi.localIP().toString().c_str());
#endif
            }

            // ---- TCP connection to the hub -------------------------
            if (!client.connected()) {
                if (lccHubConnected) {
                    lccHubConnected = false;
#ifdef DEBUG_SERIAL
                    Serial.println(F("[wifi] hub connection lost"));
#endif
                }
                xQueueReset(lccWifiTxQ);
                if (lastTry && millis() - lastTry < 5000) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }
                lastTry = millis();
                if (connectHub(client)) {
                    client.setNoDelay(true);
                    n = 0; inFrame = false;
                    lccHubConnected = true;
                    lccHubJustConnected = true;
#ifdef DEBUG_SERIAL
                    Serial.printf("[wifi] connected to LCC hub %s:%u\n",
                                  client.remoteIP().toString().c_str(), client.remotePort());
#endif
                }
                continue;
            }

            // ---- receive -------------------------------------------
            int avail = client.available();
            while (avail-- > 0) {
                int c = client.read();
                if (c < 0) break;
                if (c == ':') { inFrame = true; n = 0; continue; }
                if (!inFrame) continue;
                if (c == ';') {
                    LccFrame fr;
                    if (parse(line, n, fr)) xQueueSend(lccWifiRxQ, &fr, 0);   // drop if full
                    inFrame = false;
                } else if (c > ' ' && n < sizeof(line)) {
                    line[n++] = (char)c;
                } else if (n >= sizeof(line)) {
                    inFrame = false;                              // garbage: resync on next ':'
                }
            }

            // ---- transmit (batch queued frames into one TCP write) --
            LccFrame fr;
            uint16_t used = 0;
            while (used + 30 < sizeof(txBuf) && xQueueReceive(lccWifiTxQ, &fr, 0) == pdTRUE) {
                used += format(fr, txBuf + used);
                txBuf[used++] = '\n';
            }
            if (used) client.write((const uint8_t *)txBuf, used);

            vTaskDelay(1);
        }
    }

    static void begin() {
        lccWifiRxQ = xQueueCreate(64, sizeof(LccFrame));
        lccWifiTxQ = xQueueCreate(64, sizeof(LccFrame));
        WiFi.mode(WIFI_STA);
        WiFi.setHostname(WIFI_HOSTNAME);
        WiFi.setSleep(false);                // modem sleep adds 100+ ms latency
        WiFi.setAutoReconnect(true);
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
        xTaskCreatePinnedToCore(task, "lccwifi", 6144, nullptr, 1, nullptr, 0);
    }
    static bool rx(LccFrame &fr) { return xQueueReceive(lccWifiRxQ, &fr, 0) == pdTRUE; }
    static void tx(const LccFrame &fr) { if (lccHubConnected) xQueueSend(lccWifiTxQ, &fr, 0); }
}
#endif

// =====================================================================
//  The interface the OpenLCB library talks to
// =====================================================================
class OlcbCanClass : public OlcbCan {
  public:
    void init() override {
        static bool started = false;          // shared by the library's rx and tx objects
        if (started) return;
        started = true;
#if LCC_USES_CAN
        lccCanOk = LccCanHw::begin();
#endif
#if LCC_USES_WIFI
        LccWifi::begin();
#endif
    }
    uint8_t avail() override { return 1; }
    uint8_t read() override {
        LccFrame fr;
#if LCC_USES_CAN
        if (LccCanHw::rx(fr)) {
  #if LCC_BRIDGE
            LccWifi::tx(fr);                  // CAN bus -> hub
  #endif
            return deliver(fr);
        }
#endif
#if LCC_USES_WIFI
        if (LccWifi::rx(fr)) {
  #if LCC_BRIDGE
            LccCanHw::tx(fr, 0);              // hub -> CAN bus
  #endif
            return deliver(fr);
        }
#endif
        return 0;
    }
    uint8_t txReady() override { return 1; }
    uint8_t write(long timeout) override {
        LccFrame fr;
        fr.id = id;
        fr.len = length > 8 ? 8 : length;
        memcpy(fr.data, data, fr.len);
        bool ok = true;
#if LCC_USES_CAN
        ok = LccCanHw::tx(fr, timeout);
#endif
#if LCC_USES_WIFI
        LccWifi::tx(fr);   // WiFi-only: frames sent while the hub is down are dropped;
                           // the node re-announces itself when the hub reconnects
#endif
        if (ok) active = true;
        return ok;
    }
    uint8_t write() override { return write(0L); }

  private:
    uint8_t deliver(const LccFrame &fr) {
        id = fr.id;
        length = fr.len;
        memcpy(data, fr.data, fr.len);
        return 1;
    }
};

// ---------------------------------------------------------------------
//  Helpers for main.cpp
// ---------------------------------------------------------------------
static void lccTransportService() {
#if LCC_USES_CAN
    LccCanHw::service();
#endif
}

// Is the node currently able to reach the network?
static bool lccTransportOk() {
#if LCC_TRANSPORT == LCC_TRANSPORT_CAN
    return lccCanOk;
#elif LCC_TRANSPORT == LCC_TRANSPORT_WIFI
    return lccHubConnected;
#else
    return lccCanOk;                           // bridge: CAN is the node's home network
#endif
}

// True once each time a (new) hub connection comes up. In WiFi-only mode the
// node must then run LCC's start-up (alias reservation, Initialization
// Complete) again, because the hub treats it as a brand-new node.
static bool lccHubReconnected() {
#if LCC_USES_WIFI
    if (!lccHubJustConnected) return false;
    lccHubJustConnected = false;
    return true;
#else
    return false;
#endif
}

static const char *lccTransportName() {
#if LCC_TRANSPORT == LCC_TRANSPORT_CAN
    return "CAN";
#elif LCC_TRANSPORT == LCC_TRANSPORT_WIFI
    return "WiFi hub";
#else
    return "CAN + WiFi hub bridge";
#endif
}
