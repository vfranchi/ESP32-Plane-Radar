#pragma once

#include <cstdint>

#include <driver/gpio.h>

namespace config {

// --- Wi-Fi portal ---
constexpr char kPortalApName[] = "PlaneRadar-Setup";
constexpr char kPortalIp[] = "192.168.4.1";
/** mDNS host (no ".local" suffix); browser: http://plane-radar.local */
constexpr char kPortalHostname[] = "plane-radar";
constexpr char kPortalHostUrl[] = "plane-radar.local";
/** Caption on the boot IP splash, above the address. */
constexpr char kSplashLabel[] = "Config Portal";

/** Per-attempt STA connect wait (ms); retried kWifiConnectAttempts times. */
constexpr unsigned long kWifiConnectAttemptMs = 15000;
constexpr uint8_t kWifiConnectAttempts = 3;
constexpr unsigned long kWifiPortalTimeoutSec = 0;  // 0 = no timeout while configuring
constexpr unsigned long kWifiConnectingFrameMs = 50;
/** Wait after disconnect before reconnecting (avoids portal on brief drops). */
constexpr unsigned long kWifiDownGraceMs = 4000;
/** Minimum interval between background reconnect tries. */
constexpr unsigned long kWifiReconnectIntervalMs = 15000;
/**
 * Half-open link detection. WiFi.status() can stay WL_CONNECTED while every
 * TCP/TLS handshake dies: the driver keeps the association, the path does not
 * carry data, and nothing in the drop path above ever fires. The feed poll is
 * the only probe already being paid for, so its socket-layer failures drive
 * this. At the 5 s poll interval, 4 in a row is ~20 s of dead traffic with the
 * radar still drawing a stale frame.
 */
constexpr uint16_t kLinkFailStreakLimit = 4;
/** Half-open links a non-blocking nudge may fail to cure before the board reboots. */
constexpr uint8_t kLinkNudgesBeforeRestart = 1;
/** Serial link-health line cadence (ms); DEBUG builds only. */
constexpr unsigned long kWifiHealthLogMs = 5000;

// --- BOOT button (ESP32-C3 Super Mini, active LOW) ---
constexpr gpio_num_t kBootPin = GPIO_NUM_9;
constexpr unsigned long kBootResetHoldMs = 3000UL;
/** Ignore BOOT taps shorter than this (debounce). */
constexpr unsigned long kBootTapMinMs = 40UL;

// --- Display: GC9A01 1.28" round 240×240 (SPI) ---
constexpr gpio_num_t kDisplayPinRst = GPIO_NUM_0;
constexpr gpio_num_t kDisplayPinCs = GPIO_NUM_1;
constexpr gpio_num_t kDisplayPinDc = GPIO_NUM_10;
constexpr gpio_num_t kDisplayPinMosi = GPIO_NUM_3;  // display SDA
constexpr gpio_num_t kDisplayPinSclk = GPIO_NUM_4;  // display SCL

constexpr int kDisplayWidth = 240;
constexpr int kDisplayHeight = 240;

constexpr uint32_t kDisplaySpiWriteHz = 40000000;
// GC9A01 modules often need invert + BGR for correct black/green output
constexpr bool kDisplayInvert = true;
constexpr bool kDisplayRgbOrder = true;

// --- Radar center defaults (overridden via WiFi setup portal) ---
/**
 * How long the local IP stays on screen after the first Wi-Fi connect. It is the
 * only way to read the config portal's address off the device itself.
 */
constexpr unsigned long kSplashIpDurationMs = 7000;

constexpr double kDefaultRadarLat = 52.3676;
constexpr double kDefaultRadarLon = 4.9041;

/** Poll adsb.fi (API public limit: 1 req/s). */
constexpr unsigned long kAdsbFetchIntervalMs = 5000;
/**
 * While following a flight the target lookup takes every poll, so the surrounding
 * traffic is refreshed every Nth poll only -- and that is the cadence the area
 * list (and its dead-reckoning base time) actually runs at.
 */
constexpr unsigned long kAdsbAreaFetchEveryPolls = 3;
/**
 * Age past which the area list counts as a dead feed and nothing is drawn. It has
 * to outlast one full refresh cycle, or a normal follow session blanks the scope
 * for a moment before every area fetch: at 3 polls x 5 s the refresh alone sits on
 * 15 s, so an equal threshold fires on any fetch latency at all.
 */
constexpr unsigned long kAircraftStaleAfterMs =
    kAdsbFetchIntervalMs * kAdsbAreaFetchEveryPolls + 10000UL;
/**
 * Hard ceiling for one fetch (ms). Each network step has its own timeout, but a
 * weak or dropped link can park a socket read past all of them and leave the
 * fetch in flight forever -- the display then sits on "fetching" until the
 * board is rebooted by hand. Past this the fetch is asked to give up; the
 * ladder lives in services/fetch_watchdog.h.
 */
constexpr unsigned long kAdsbFetchMasterTimeoutMs = 15000UL;
/**
 * Time the fetch gets to honour that abort before the board is restarted (ms).
 * A fetch wedged inside a socket syscall never checks the flag, and killing the
 * task from outside is unsafe -- it may hold the heap lock, the NVS lock or the
 * aircraft mutex -- so the last resort is a restart. nvs keeps WiFi, location
 * and range, so the radar comes back configured.
 */
constexpr unsigned long kAdsbFetchAbortGraceMs = 5000UL;
/** Redraw cadence; aircraft are dead-reckoned along their track/speed so motion
 *  is smooth. ~4 Hz = 250 ms (panel scanout caps at ~24 Hz; the full-frame
 *  recompose+present is the practical limit ~10-15 Hz). */
constexpr unsigned long kRadarRedrawIntervalMs = 250;
/** Legacy scale unused — fetch uses radar::fetchRadiusKm() to screen edge. */
constexpr float kAdsbFetchRadiusScale = 1.0f;
/** false = hide aircraft with alt_baro "ground"; true = show them too. */
constexpr bool kAdsbShowGroundAircraft = false;

// --- UI colors (RGB565) — status screens ---
constexpr uint16_t kColorBlack = 0x0000;
constexpr uint16_t kColorYellow = 0xFFE0;
constexpr uint16_t kTextOnYellow = kColorBlack;
constexpr uint16_t kTextOnBlack = 0xFFFF;

// --- MQTT / Home Assistant ---
/** Defaults applied when the matching portal field is left EMPTY. The firmware
 *  ships no broker address on purpose: host/user/pass are typed by the user in
 *  the config portal, and an empty host keeps MQTT inert. */
constexpr uint16_t kMqttDefaultPort = 1883;
constexpr char kMqttDefaultTopicPrefix[] = "planeradar";
constexpr char kMqttDefaultDiscoveryPrefix[] = "homeassistant";
constexpr char kMqttDefaultDeviceName[] = "Plane Radar";
/** Telemetry cadence once discovery is published. */
constexpr unsigned long kMqttStateIntervalMs = 10000UL;
/** Gap between discovery publishes: the socket needs time to drain. */
constexpr unsigned long kMqttDiscoverySpacingMs = 250UL;
/** Minimum gap between connect attempts after a failure. */
constexpr unsigned long kMqttReconnectIntervalMs = 5000UL;
/** Skip telemetry below this free heap. The board runs at ~14 KB once the
 *  display sprite and WiFi are up, so a high bar here silently froze every
 *  sensor (measured: telemetry never published again after ~13 KB). Publishing
 *  a 640 B payload at 14 KB is harmless; the real conflict is a publish racing
 *  the fetch, which fetchInProgress() already prevents. */
constexpr size_t kMqttMinFreeHeap = 8000;
/** Re-publish the retained discovery after this long without one: the radar
 *  reconnects every fetch cycle, and the burst must not run every time. */
constexpr unsigned long kMqttDiscoveryRefreshMs = 600000UL;
/** Advertised in dev.sw. */
constexpr char kMqttSwVersion[] = "1.1.0-mqtt";
/** Must match the -DMQTT_MAX_PACKET_SIZE build flag (asserted in mqtt_client.cpp):
 *  the ceiling covers topic + payload + header, not the payload alone. */
constexpr size_t kMqttPacketSize = 768;

}  // namespace config
