/**
 * Plane Radar — WiFi setup, then radar UI on the round GC9A01 display.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_heap_caps.h>

#include <cstring>

#include "config.h"
#include "hardware/display.h"
#include "services/adsb_client.h"
#include "services/fa_client.h"
#include "services/link_watchdog.h"
#include "services/opensky_fallback.h"
#include "services/wall_clock.h"
#include "services/fetch_watchdog.h"
#include "services/flight_follow.h"
#include "services/mqtt_client.h"
#include "services/radar_location.h"
#include "services/wifi_setup.h"
#include "ui/radar_display.h"
#include "ui/radar_range.h"
#include "ui/status_screens.h"

namespace {

// --- Timing instrumentation ------------------------------------------------
// Two lines, deliberately different shapes:
//   loop:   once a second, avg/max over the iterations -- a per-iteration print
//           at ~100 Hz would flood the port and dwarf what is being measured.
//   redraw: every 4 Hz refresh, because that number has to stay under the frame
//           budget. The delay(10) at the end of loop() is excluded from both:
//           idle time is not work.
unsigned long g_loop_sum_us = 0;
unsigned long g_loop_max_us = 0;
unsigned long g_loop_iters = 0;
unsigned long g_loop_log_ms = 0;
// Redraw time is recorded and printed AFTER the loop sample is closed: the
// Serial.write itself costs a few ms at 115200, and printing inside the window
// would charge it to the loop (and to the redraw, if it ran before the read).
unsigned long g_redraw_us = 0;
bool g_redraw_full = false;

bool g_radar_visible = false;
unsigned long g_wifi_down_since = 0;
unsigned long g_last_reconnect_ms = 0;
unsigned long g_last_redraw_ms = 0;
// millis() when the fetch was asked to give up; 0 = no abort pending.
unsigned long g_fetch_abort_ms = 0;
// Link liveness. WiFi.status() can sit at WL_CONNECTED through a half-open link:
// the driver keeps the association while every TCP/TLS handshake dies, so the
// drop path below never fires and the radar draws a stale frame until a manual
// reset. The feed poll is the only probe already being paid for, so its
// socket-layer failures are what escalate here.
uint8_t g_link_nudges_since_ok = 0;
uint32_t g_link_ok_seen = 0;
unsigned long g_wifi_health_ms = 0;

void showRadarIfConnected() {
  if (WiFi.status() != WL_CONNECTED) {
    g_radar_visible = false;
    return;
  }
  const unsigned long started_us = micros();
  ui::radarDisplayDraw();
  g_redraw_us = micros() - started_us;
  g_redraw_full = true;
  g_radar_visible = true;
}

/**
 * Put the device's LAN address on screen for a few seconds after the first Wi-Fi
 * connect: it is where the config portal lives, and the only way to read it from
 * the device itself. Skipped when there is no address yet.
 */
void showIpSplashOnce() {
  const IPAddress ip = WiFi.localIP();
  if (ip[0] == 0 && ip[1] == 0 && ip[2] == 0 && ip[3] == 0) {
    return;
  }
  char text[16];
  snprintf(text, sizeof(text), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  Serial.printf("splash: showing %s for %lu ms\n", text,
                config::kSplashIpDurationMs);
  ui::radarDisplayShowIpSplash(text, config::kSplashIpDurationMs);
}

void onRangeTap() {
  ui::radar::rangeNext();
  char range_label[12];
  ui::radar::formatCurrentRing3Label(range_label, sizeof(range_label));
  Serial.printf("Range: %s (outer ~%.0f km)\n", range_label,
                ui::radar::rangeCurrent().outer_km);

  if (g_radar_visible && WiFi.status() == WL_CONNECTED) {
    ui::radarDisplayDraw();
  }
}

// A single BOOT tap cycles the range, but it is held back for one double-tap window so a
// second tap can cancel it: without the delay the first tap has already changed the range
// by the time the second one arrives. With no flight followed the double tap is swallowed
// rather than cycling twice -- invisible to the user, and the gesture stays unambiguous.
constexpr unsigned long kDoubleTapWindowMs = 350;
bool g_tap_pending = false;
unsigned long g_tap_pending_ms = 0;

void handleBootButton() {
  bootButtonPollLongPress();

  if (bootButtonConsumeTap()) {
    const unsigned long since = millis() - g_tap_pending_ms;
    if (g_tap_pending && since <= kDoubleTapWindowMs) {
      g_tap_pending = false;
      if (services::follow::target().active) {
        services::follow::reset();
        Serial.println("follow: stopped by BOOT double tap");
      }
      return;
    }
    if (g_tap_pending) {
      g_tap_pending = false;  // the window had already run out: deliver it now
      onRangeTap();
    }
    g_tap_pending = true;
    g_tap_pending_ms = millis();
    return;
  }

  if (g_tap_pending && (millis() - g_tap_pending_ms) > kDoubleTapWindowMs) {
    g_tap_pending = false;
    onRangeTap();
  }
}

/**
 * 'T' on the serial port followed by a callsign or hex code sets the followed flight.
 * A bench convenience -- the config portal is the real path -- and it is the only way to
 * aim follow mode at a flight without opening the portal.
 */
void readFollowTargetFromSerial() {
  char buf[services::follow::kIdLen] = {};
  size_t n = 0;
  const unsigned long deadline = millis() + 1000;
  while (millis() < deadline && n + 1 < sizeof(buf)) {
    if (Serial.available() > 0) {
      const int c = Serial.read();
      if (c == '\n' || c == '\r') {
        break;
      }
      buf[n++] = static_cast<char>(c);
    } else {
      delay(5);
    }
  }
  buf[n] = '\0';
  services::follow::setTargetFromPortal(buf);
}

// ADS-B fetch runs on its own task: the HTTPS request blocks for ~1-2 s, and
// keeping it off the main loop lets the radar keep redrawing (dead-reckoned) at
// 4 Hz throughout. The task publishes into the shared aircraft buffer under a
// lock; the render loop reads a snapshot.
void adsbFetchTask(void*) {
  unsigned poll = 0;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      if (services::follow::target().active) {
        // The followed flight is the whole point, so it is looked up every poll. The
        // surrounding traffic only needs refreshing now and then, which is what keeps
        // this inside the feed's one-request-per-second limit.
        const services::follow::Target& tgt = services::follow::target();
        services::adsb::fetchTarget(tgt.id, tgt.is_hex);

        services::adsb::Aircraft target{};
        bool found = services::adsb::targetSnapshot(&target);
        const bool primary = found && !services::adsb::targetFromFallback();
        if (found && tgt.is_hex && target.callsign[0] != '\0') {
          // A hex target: the panel should still name the flight when the name is known.
          services::follow::setDisplayId(target.callsign);
        }
        if (primary && target.hex_valid) {
          // Learn the ICAO address while the feed still has the flight: OpenSky has no
          // callsign search, so this hex is what makes the fallback possible later.
          services::follow::noteTargetHex(target.hex);
        }

        if (!primary && services::follow::targetHex()[0] != '\0' &&
            services::open_sky::dueNow(millis())) {
          // adsb.fi is a network of ground receivers: a flight leaves it over water or in
          // a coverage hole while OpenSky still has it. One credit, one aircraft.
          services::open_sky::noteAttempt(millis());
          services::open_sky::Fix fix;
          if (services::open_sky::lookupFix(services::follow::targetHex(), &fix)) {
            services::adsb::Aircraft fb{};
            fb.lat = fix.lat;
            fb.lon = fix.lon;
            fb.track_deg = fix.track_deg;
            fb.track_valid = fix.track_valid;
            fb.nose_deg = fix.track_deg;
            fb.on_ground = fix.on_ground;
            fb.gs_knots = fix.gs_knots;
            fb.pos_age_ms = fix.pos_age_ms;
            strncpy(fb.alt, fix.alt, sizeof(fb.alt));
            // Identity the feed never gave us: the fallback row carries the callsign, and
            // for a hex target that is the only way the panel can name the flight.
            strncpy(fb.callsign, fix.callsign, sizeof(fb.callsign));
            fb.alt_ft = 0;
            services::adsb::setTargetFromFallback(fb);
            found = services::adsb::targetSnapshot(&target);
          } else {
            services::open_sky::nextAttemptMs(services::clock::nowEpoch(millis()));
          }
        }
        // The source flag follows what is actually being drawn: a fallback fix, or the
        // hold-over of one, is not the feed.
        if (services::adsb::targetFromFallback()) {
          services::follow::setFixFromFallback(true);
        } else if (primary) {
          services::follow::setFixFromFallback(false);
        }
        // Fast and off the apron: that is "live". Ground speed alone is not enough -- a
        // taxiing jet passes 40 kt, and a receiver that reports it at "0 ft" instead of
        // "ground" would otherwise make a landed airframe look airborne.
        const bool airborne = found &&
                              target.gs_knots >= services::follow::kAirborneGsKnots &&
                              !target.on_ground;
        services::follow::onReport(found, airborne, target.lat, target.lon,
                                   target.gs_knots, millis());

        if (poll % config::kAdsbAreaFetchEveryPolls == 0) {
          services::adsb::fetchUpdate(services::location::centerLat(),
                                      services::location::centerLon(),
                                      ui::radar::fetchRadiusKm());
        }

        if (services::follow::routeWanted()) {
          // Once per flight, not once per poll: the leg is static, and this is the only
          // request that needs a second TLS handshake. A Mode-S hex target has no
          // callsign, so the tail number the feed reported is the only handle AeroAPI
          // takes.
          services::follow::noteRouteAttempt();
          const char* ident = tgt.id;
          bool is_registration = false;
          if (tgt.is_hex) {
            // AeroAPI takes a callsign, a registration or a fa_flight_id -- never an ICAO
            // hex. The callsign is the better handle and the OpenSky fallback supplies it
            // for exactly the flights the feed can no longer name.
            services::adsb::Aircraft hex_target{};
            if (services::adsb::targetSnapshot(&hex_target) &&
                hex_target.callsign[0] != '\0') {
              ident = hex_target.callsign;
            } else if (services::adsb::targetSnapshot(&hex_target) &&
                       hex_target.registration[0] != '\0') {
              ident = hex_target.registration;
              is_registration = true;
            } else {
              ident = "";  // nothing AeroAPI could resolve: skip without spending a call
            }
          }
          services::fa::RouteResult route;
          if (ident[0] != '\0' && services::fa::lookupRoute(ident, is_registration, &route)) {
            services::follow::setRouteFromLookup(route.origin, route.dest,
                                                 route.arrival_epoch, route.clock_epoch);
          } else if (route.low_block) {
            // The handshake did not fit: keep any route already known and retry shortly
            // instead of blanking the panel for five minutes.
            services::follow::noteRouteDeferred();
          } else if (route.attempted) {
            services::follow::noteRouteFailure();
          }
        }
      } else {
        // The MQTT client stays connected across the fetch: halving the frame
        // sprite (RGB332, 57.6 KB) leaves a ~40 KB largest block, which is what
        // the 2x16 KB mbedtls buffers need, so no yield is necessary any more.
        services::adsb::fetchUpdate(services::location::centerLat(),
                                    services::location::centerLon(),
                                    ui::radar::fetchRadiusKm());
      }
      ++poll;
    }
    vTaskDelay(pdMS_TO_TICKS(config::kAdsbFetchIntervalMs));
  }
}

/**
 * Liveness for a link that lies. kLinkFailStreakLimit feed polls dying at the
 * socket/TLS layer with WiFi.status() still CONNECTED is a half-open link: nudge
 * the driver (non-blocking, keeps the radio and the credentials). If a fresh
 * streak of the same size follows with no successful poll in between, the nudge
 * did not cure it and the board reboots into a clean association -- NVS keeps
 * WiFi, location and range, so it comes back configured.
 *
 * Real HTTP errors (404/429/500) never reach this: they came back over a working
 * link, so adsb::noteLinkResult() clears the streak instead. A rate limit must
 * not be able to reboot the board.
 */
void linkWatchdog() {
  // A successful poll is the only proof the link works, so it clears the nudges
  // spent on this outage: a link that recovers and dies again earns a fresh nudge
  // instead of a reboot.
  const uint32_t ok = services::adsb::linkOkCount();
  if (ok != g_link_ok_seen) {
    g_link_ok_seen = ok;
    g_link_nudges_since_ok = 0;
  }

  const services::link::Limits limits{config::kLinkFailStreakLimit,
                                      config::kLinkNudgesBeforeRestart};
  const services::link::Action action = services::link::linkWatchdogStep(
      WiFi.status() == WL_CONNECTED, services::adsb::linkFailStreak(),
      g_link_nudges_since_ok, limits);
  if (action == services::link::Action::kNone) {
    return;
  }
  services::adsb::clearLinkFailStreak();

  if (action == services::link::Action::kRestart) {
    Serial.printf("wifi: link still dead after a nudge (%u nudges, rssi %d dBm) "
                  "-- restarting the board\n",
                  static_cast<unsigned>(g_link_nudges_since_ok),
                  static_cast<int>(WiFi.RSSI()));
    Serial.flush();
    ESP.restart();
  }

  ++g_link_nudges_since_ok;
  Serial.printf("wifi: link looks dead under WL_CONNECTED -- %u feed polls failed at "
                "the socket/TLS layer, rssi %d dBm, drops %lu; nudging the driver\n",
                static_cast<unsigned>(config::kLinkFailStreakLimit),
                static_cast<int>(WiFi.RSSI()),
                static_cast<unsigned long>(wifiDrops()));
  wifiLinkNudge();
}

/**
 * Master timeout for the fetch. Its own timeouts do not cover a socket read
 * parked by a weak or dropped link, which is what left the display stuck on
 * "fetching" until a manual reboot. Past kAdsbFetchMasterTimeoutMs the fetch is
 * asked to give up; if it never returns, the board restarts -- nvs keeps WiFi,
 * location and range, so it comes back configured.
 */
void adsbWatchdog() {
  using services::adsb::FetchWatchdogAction;
  const bool aborted = g_fetch_abort_ms != 0;
  const services::adsb::FetchWatchdogLimits limits{config::kAdsbFetchMasterTimeoutMs,
                                                   config::kAdsbFetchAbortGraceMs};

  switch (services::adsb::fetchWatchdogStep(services::adsb::fetchInProgress(),
                                            services::adsb::fetchElapsedMs(), aborted,
                                            aborted ? millis() - g_fetch_abort_ms : 0,
                                            limits)) {
    case FetchWatchdogAction::kIdle:
      g_fetch_abort_ms = 0;
      break;
    case FetchWatchdogAction::kWait:
      break;
    case FetchWatchdogAction::kAbort: {
      const unsigned long elapsed = services::adsb::fetchElapsedMs();
      Serial.printf("adsb: fetch stuck for %lu ms -- aborting\n", elapsed);
      services::adsb::requestFetchAbort();
      g_fetch_abort_ms = millis();
      break;
    }
    case FetchWatchdogAction::kRestart:
      Serial.println("adsb: fetch never returned -- restarting the board");
      Serial.flush();
      ESP.restart();
      break;
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("Plane Radar");

  bootButtonInit();
  displayInit();
  if (wifiShowsSetupScreenOnBoot()) {
    statusScreenPortal();
  }
  services::location::init();
  ui::radar::rangeInit();
  services::adsb::init();
  services::follow::init();
  services::fa::loadKey();
  services::mqtt::init();

  if (wifiSetupConnect()) {
    // Armed before the first draw, so the very first frame already carries it.
    // Boot only: a mid-session reconnect must not drop a plate on the user.
    showIpSplashOnce();
    showRadarIfConnected();
  }

  // Start the background ADS-B fetch (pinned to core 0, away from the render
  // loop on core 1). It checks Wi-Fi state each cycle.
  xTaskCreatePinnedToCore(adsbFetchTask, "adsb", 16384, nullptr, 1, nullptr, 0);
}

void loop() {
  const unsigned long iter_start_us = micros();
  handleBootButton();

  if (Serial.available() > 0) {
    const int cmd = Serial.read();
    if (cmd == 'F') {
      // Dumps the frame sprite (see ui::radarDisplayDumpFrame).
      ui::radarDisplayDumpFrame();
    } else if (cmd == 'T') {
      readFollowTargetFromSerial();
    }
  }
  wifiLoop();
  linkWatchdog();
  adsbWatchdog();
  services::mqtt::loop();

  if (WiFi.status() != WL_CONNECTED) {
    // The transition itself is logged by wifiStatusLogTick() (wifi_setup.cpp),
    // with the driver's disconnect reason -- no second line here.
    g_radar_visible = false;

    if (g_wifi_down_since == 0) {
      g_wifi_down_since = millis();
    }

    const unsigned long down_ms = millis() - g_wifi_down_since;
    if (down_ms >= config::kWifiDownGraceMs &&
        millis() - g_last_reconnect_ms >= config::kWifiReconnectIntervalMs) {
      g_last_reconnect_ms = millis();
      if (wifiReconnect()) {
        g_wifi_down_since = 0;
        showRadarIfConnected();
      }
    }
  } else {
    g_wifi_down_since = 0;
    if (!g_radar_visible) {
      showRadarIfConnected();
    } else if (millis() - g_last_redraw_ms >= config::kRadarRedrawIntervalMs) {
      // Redraw at 4 Hz with dead-reckoned positions; the ADS-B fetch runs on
      // its own task (adsbFetchTask).
      g_last_redraw_ms = millis();
      const unsigned long started_us = micros();
      ui::radarDisplayRefreshAircraft();
      g_redraw_us = micros() - started_us;
      g_redraw_full = false;
    }
  }

  // Closed before the idle delay: "loop time" here means work, not waiting.
  const unsigned long iter_us = micros() - iter_start_us;
  g_loop_sum_us += iter_us;
  if (iter_us > g_loop_max_us) {
    g_loop_max_us = iter_us;
  }
  ++g_loop_iters;

  // Printed outside every measured window, so neither number pays for its own log.
  if (g_redraw_us != 0) {
#ifdef DEBUG
    if (g_redraw_full) {
      Serial.printf("redraw: %lu us (full)\n", g_redraw_us);
    } else {
      Serial.printf("redraw: %lu us\n", g_redraw_us);
    }
#endif
    g_redraw_us = 0;
  }

  if (millis() - g_loop_log_ms >= 1000UL) {
    g_loop_log_ms = millis();
#ifdef DEBUG
    // Link-health heartbeat: the state the drop log cannot show, because a
    // half-open link never changes WiFi.status(). linkfails is the streak that
    // drives linkWatchdog(); if it climbs while status says CONNECTED, the radio
    // hears the AP but the AP (or the path) does not hear the radar.
    if (millis() - g_wifi_health_ms >= config::kWifiHealthLogMs) {
      g_wifi_health_ms = millis();
      Serial.printf(
          "wifi health: %s, ip %s, rssi %d dBm, %s for %lu.%lu s, drops %lu, "
          "nudges %lu, linkfails %u/%u, ac %u\n",
          wifiStatusName(WiFi.status()), WiFi.localIP().toString().c_str(),
          static_cast<int>(WiFi.RSSI()),
          WiFi.status() == WL_CONNECTED ? "up" : "down",
          (millis() - wifiStatusSinceMs()) / 1000UL,
          ((millis() - wifiStatusSinceMs()) % 1000UL) / 100UL,
          static_cast<unsigned long>(wifiDrops()),
          static_cast<unsigned long>(wifiLinkNudges()),
          static_cast<unsigned>(services::adsb::linkFailStreak()),
          static_cast<unsigned>(config::kLinkFailStreakLimit),
          static_cast<unsigned>(services::adsb::aircraftCount()));
    }
    Serial.printf("loop: avg %lu us, max %lu us, %lu iters\n",
                  g_loop_sum_us / g_loop_iters, g_loop_max_us, g_loop_iters);
    // Largest free block, not just the free total: the TLS handshake needs one
    // big contiguous chunk, so a healthy free heap with a small block still fails.
    Serial.printf("heap %lu free of %lu, largest block %lu\n",
                  static_cast<unsigned long>(ESP.getFreeHeap()),
                  static_cast<unsigned long>(ESP.getHeapSize()),
                  static_cast<unsigned long>(
                      heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
#endif
    g_loop_sum_us = 0;
    g_loop_max_us = 0;
    g_loop_iters = 0;
  }

  delay(10);
}
