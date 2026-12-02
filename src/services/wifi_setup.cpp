#include "services/wifi_setup.h"

#include <WiFi.h>
#include <WiFiManager.h>

#include <cstdio>
#include <cstring>

#include <Preferences.h>
#include <esp_system.h>
#include <esp_wifi.h>

#ifdef WM_MDNS
#include <ESPmDNS.h>
#endif

#include "config.h"
#include "services/fa_client.h"
#include "services/flight_follow.h"
#include "services/mqtt_config.h"
#include "services/mqtt_client.h"
#include "services/radar_location.h"
#include "ui/radar_range.h"
#include "ui/status_screens.h"

/**
 * 19.5 dBm, not the 8.5 dBm this board used to run at. RSSI only measures what
 * the radar HEARS: at 8.5 dBm the AP barely heard IT, which produces a link that
 * associates, keeps WL_CONNECTED, and then drops mid-TLS (start_ssl_client -1 /
 * -29312, MQTT rc=-2/-4). If the SuperMini browns out under the peak current,
 * step down to WIFI_POWER_15dBm -- not back to 8.5, that is below the noise.
 */
constexpr wifi_power_t kTxPower = WIFI_POWER_19_5dBm;

portMUX_TYPE s_boot_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool s_boot_tap_pending = false;
volatile bool s_boot_is_down = false;
volatile unsigned long s_boot_down_ms = 0;
bool s_long_press_handled = false;
bool s_boot_interrupt_attached = false;

void IRAM_ATTR onBootButtonIsr() {
  const bool down = digitalRead(config::kBootPin) == LOW;
  const unsigned long now = millis();
  portENTER_CRITICAL_ISR(&s_boot_mux);
  if (down) {
    s_boot_is_down = true;
    s_boot_down_ms = now;
  } else if (s_boot_is_down) {
    const unsigned long held = now - s_boot_down_ms;
    if (held >= config::kBootTapMinMs && held < config::kBootResetHoldMs) {
      s_boot_tap_pending = true;
    }
    s_boot_is_down = false;
  }
  portEXIT_CRITICAL_ISR(&s_boot_mux);
}

void initBootButton() {
  pinMode(config::kBootPin, INPUT_PULLUP);
  if (s_boot_interrupt_attached) {
    return;
  }
  attachInterrupt(digitalPinToInterrupt(static_cast<uint8_t>(config::kBootPin)),
                  onBootButtonIsr, CHANGE);
  s_boot_interrupt_attached = true;
}

namespace {

/** Separate from planeradar prefs (rangeInit) to avoid NVS handle conflicts. */
constexpr char kWifiPrefsNamespace[] = "wifi";
constexpr char kPrefsForcePortalKey[] = "portal";

bool s_force_config_portal = false;
WiFiManager s_wm;
bool s_wm_configured = false;

void ensureWifiManager();
void startLanWebPortal();
void stopLanWebPortal();
bool wifiLinkUp();

constexpr int kCoordParamLen = 20;
constexpr char kCoordInputAttrs[] =
    " type=\"number\" step=\"0.000001\"";
/** Max chars of a 16-bit port; must match the parameter's constructor length,
 *  because setValue() reallocates when the two disagree. */
constexpr int kPortParamLen = 6;

WiFiManagerParameter s_param_lat("radar_lat", "Latitude (deg)", "0",
                                kCoordParamLen, kCoordInputAttrs);
WiFiManagerParameter s_param_lon("radar_lon", "Longitude (deg)", "0",
                                kCoordParamLen, kCoordInputAttrs);

char s_miles_checkbox_attrs[32] = "type=\"checkbox\"";
WiFiManagerParameter s_param_miles("use_miles", "Display distances in miles", "T", 2,
                                   s_miles_checkbox_attrs, WFM_LABEL_AFTER);

char s_runways_checkbox_attrs[32] = "type=\"checkbox\"";
WiFiManagerParameter s_param_runways("show_runways", "Show airport runways", "T", 2,
                                     s_runways_checkbox_attrs, WFM_LABEL_AFTER);

char s_debug_checkbox_attrs[32] = "type=\"checkbox\"";
WiFiManagerParameter s_param_debug("debug_overlay",
                                   "Debug overlay (fetch dot + Wi-Fi dBm)", "T", 2,
                                   s_debug_checkbox_attrs, WFM_LABEL_AFTER);

// Follow one flight. Starts EMPTY like every other text field, and empty means off:
// a blank value is not "look up nothing", it clears the target.
constexpr int kFollowParamLen = services::follow::kIdLen - 1;  // 8 characters
WiFiManagerParameter s_param_follow("follow_id",
                                    "<br/>Follow flight (callsign or Mode-S hex, blank = off)", "",
                                    kFollowParamLen,
                                    " type=\"text\" placeholder=\"e.g. GLO1724\"");

// FlightAware AeroAPI key. Masked like the broker password, starts EMPTY, and an empty
// value simply disables the route lookup -- the radar works without it. It is stored in
// NVS next to the other settings, so the long-press wipe clears it too.
WiFiManagerParameter s_param_fa_key("fa_key", "<br/>FlightAware AeroAPI key", "",
                                    services::fa::kKeyLen - 1,
                                    " type=\"password\" placeholder=\"AeroAPI key\"");

// MQTT / Home Assistant. Every text field starts EMPTY on purpose: the firmware
// ships no broker address, and an empty host keeps MQTT inert. The hints are
// placeholders only, never pre-filled values.
char s_mqtt_on_checkbox_attrs[32] = "type=\"checkbox\"";
WiFiManagerParameter s_param_mqtt_on("mqtt_on", "Publish to Home Assistant (MQTT)", "T", 2,
                                     s_mqtt_on_checkbox_attrs, WFM_LABEL_AFTER);
WiFiManagerParameter s_param_mqtt_host("mqtt_host", "<br/>MQTT broker host", "", 64,
                                       " type=\"text\" placeholder=\"e.g. 192.168.0.10\"");
WiFiManagerParameter s_param_mqtt_port("mqtt_port", "MQTT broker port", "", kPortParamLen,
                                       " type=\"number\" min=\"1\" max=\"65535\""
                                       " placeholder=\"1883\"");
WiFiManagerParameter s_param_mqtt_user("mqtt_user", "MQTT username", "", 32,
                                       " type=\"text\" placeholder=\"mqtt user\"");
WiFiManagerParameter s_param_mqtt_pass("mqtt_pass", "MQTT password", "", 96,
                                       " type=\"password\" placeholder=\"broker password\"");
WiFiManagerParameter s_param_mqtt_topic("mqtt_topic", "MQTT base topic", "", 40,
                                        " type=\"text\" placeholder=\"planeradar/&lt;mac&gt;\"");
WiFiManagerParameter s_param_mqtt_prefix("mqtt_prefix", "HA discovery prefix", "", 32,
                                         " type=\"text\" placeholder=\"homeassistant\"");
WiFiManagerParameter s_param_mqtt_name("mqtt_name", "Device name in Home Assistant", "", 40,
                                       " type=\"text\" placeholder=\"Plane Radar\"");

void refreshPortalParamValues() {
  char lat_buf[kCoordParamLen + 1];
  char lon_buf[kCoordParamLen + 1];
  snprintf(lat_buf, sizeof(lat_buf), "%.6f", services::location::lat());
  snprintf(lon_buf, sizeof(lon_buf), "%.6f", services::location::lon());
  s_param_lat.setValue(lat_buf, kCoordParamLen);
  s_param_lon.setValue(lon_buf, kCoordParamLen);
  snprintf(s_miles_checkbox_attrs, sizeof(s_miles_checkbox_attrs), "type=\"checkbox\"%s",
           ui::radar::useMiles() ? " checked" : "");
  s_param_miles.setValue("T", 2);
  snprintf(s_runways_checkbox_attrs, sizeof(s_runways_checkbox_attrs),
           "type=\"checkbox\"%s", ui::radar::showRunways() ? " checked" : "");
  s_param_runways.setValue("T", 2);
  snprintf(s_debug_checkbox_attrs, sizeof(s_debug_checkbox_attrs),
           "type=\"checkbox\"%s", ui::radar::debugOverlay() ? " checked" : "");
  s_param_debug.setValue("T", 2);
  s_param_follow.setValue(services::follow::target().id, kFollowParamLen);
  s_param_fa_key.setValue(services::fa::apiKey(), services::fa::kKeyLen - 1);

  services::mqtt::MqttConfig mqtt{};
  services::mqtt::loadConfig(mqtt);
  snprintf(s_mqtt_on_checkbox_attrs, sizeof(s_mqtt_on_checkbox_attrs),
           "type=\"checkbox\"%s", mqtt.enabled ? " checked" : "");
  s_param_mqtt_on.setValue("T", 2);
  s_param_mqtt_host.setValue(mqtt.host, services::mqtt::kBrokerHostLen);
  // The port is only shown when it differs from the default: an untouched field
  // stays empty (placeholder carries the suggestion), like every other field.
  char port_buf[8];
  if (mqtt.port != config::kMqttDefaultPort) {
    snprintf(port_buf, sizeof(port_buf), "%u", static_cast<unsigned>(mqtt.port));
  } else {
    port_buf[0] = '\0';
  }
  s_param_mqtt_port.setValue(port_buf, kPortParamLen);
  s_param_mqtt_user.setValue(mqtt.user, services::mqtt::kBrokerUserLen);
  s_param_mqtt_pass.setValue(mqtt.pass, services::mqtt::kBrokerPassLen);
  s_param_mqtt_topic.setValue(mqtt.topic, services::mqtt::kTopicLen);
  s_param_mqtt_prefix.setValue(mqtt.prefix, services::mqtt::kPrefixLen);
  s_param_mqtt_name.setValue(mqtt.name, services::mqtt::kDeviceNameLen);
}

void onPortalParamsSaved() {
  if (!services::location::saveFromStrings(s_param_lat.getValue(),
                                           s_param_lon.getValue())) {
    Serial.println("Invalid lat/lon in portal — keeping previous location");
  }
  ui::radar::saveMilesFromPortal(s_param_miles.getValue());
  ui::radar::saveRunwaysFromPortal(s_param_runways.getValue());
  ui::radar::saveDebugOverlayFromPortal(s_param_debug.getValue());
  services::follow::setTargetFromPortal(s_param_follow.getValue());
  services::fa::saveKeyFromPortal(s_param_fa_key.getValue());
  services::mqtt::saveFromPortal(
      s_param_mqtt_host.getValue(), s_param_mqtt_port.getValue(),
      s_param_mqtt_user.getValue(), s_param_mqtt_pass.getValue(),
      s_param_mqtt_topic.getValue(), s_param_mqtt_prefix.getValue(),
      s_param_mqtt_name.getValue(), s_param_mqtt_on.getValue());

  refreshPortalParamValues();
  services::mqtt::init();
}

void attachPortalParams(WiFiManager& wm) {
  refreshPortalParamValues();
  wm.addParameter(&s_param_lat);
  wm.addParameter(&s_param_lon);
  wm.addParameter(&s_param_miles);
  wm.addParameter(&s_param_runways);
  wm.addParameter(&s_param_debug);
  wm.addParameter(&s_param_follow);
  wm.addParameter(&s_param_fa_key);
  wm.addParameter(&s_param_mqtt_on);
  wm.addParameter(&s_param_mqtt_host);
  wm.addParameter(&s_param_mqtt_port);
  wm.addParameter(&s_param_mqtt_user);
  wm.addParameter(&s_param_mqtt_pass);
  wm.addParameter(&s_param_mqtt_topic);
  wm.addParameter(&s_param_mqtt_prefix);
  wm.addParameter(&s_param_mqtt_name);
  wm.setSaveParamsCallback(onPortalParamsSaved);
}

void markForceConfigPortal() {
  s_force_config_portal = true;
  Preferences prefs;
  if (!prefs.begin(kWifiPrefsNamespace, false)) {
    return;
  }
  prefs.putBool(kPrefsForcePortalKey, true);
  prefs.end();
}

bool consumeForceConfigPortal() {
  if (s_force_config_portal) {
    s_force_config_portal = false;
    Preferences prefs;
    if (prefs.begin(kWifiPrefsNamespace, false)) {
      prefs.remove(kPrefsForcePortalKey);
      prefs.end();
    }
    return true;
  }

  Preferences prefs;
  if (!prefs.begin(kWifiPrefsNamespace, true)) {
    return false;
  }
  const bool pending = prefs.getBool(kPrefsForcePortalKey, false);
  prefs.end();
  if (!pending) {
    return false;
  }

  if (prefs.begin(kWifiPrefsNamespace, false)) {
    prefs.remove(kPrefsForcePortalKey);
    prefs.end();
  }
  return true;
}

bool storedWifiCredentials() {
  wifi_mode_t mode = WIFI_MODE_NULL;
  if (esp_wifi_get_mode(&mode) != ESP_OK || mode == WIFI_MODE_NULL) {
    WiFi.mode(WIFI_STA);
    delay(50);
  }

  wifi_config_t conf = {};
  if (esp_wifi_get_config(WIFI_IF_STA, &conf) != ESP_OK) {
    return false;
  }
  return conf.sta.ssid[0] != '\0';
}

void eraseWifiCredentials() {
  stopLanWebPortal();
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_OFF);
  delay(100);

  ensureWifiManager();
  WiFi.persistent(true);
  s_wm.resetSettings();
  s_wm.erase();
  WiFi.disconnect(true, true);
  WiFi.persistent(false);

  WiFi.mode(WIFI_OFF);
  delay(100);
}

void resetWifiCredentials() {
  markForceConfigPortal();
  eraseWifiCredentials();
  services::location::clear();
  ui::radar::unitsReset();
  services::follow::reset();
  services::mqtt::clearConfig();
  services::fa::saveKeyFromPortal("");
  Serial.println(
      "WiFi credentials, location, units, follow target, MQTT config and FlightAware key "
      "cleared");
}

void onConfigPortalApStarted(WiFiManager*) {
  WiFi.setTxPower(kTxPower);
  statusScreenPortal();
#ifdef WM_MDNS
  if (MDNS.begin(config::kPortalHostname)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("Setup portal: http://%s.local (or http://%s)\n",
                  config::kPortalHostname, config::kPortalIp);
  } else {
    Serial.printf("Setup portal: http://%s (mDNS unavailable)\n", config::kPortalIp);
  }
#else
  Serial.printf("Setup portal: http://%s\n", config::kPortalIp);
#endif
}

bool wifiLinkUp() {
  return WiFi.status() == WL_CONNECTED &&
         WiFi.localIP() != IPAddress(0, 0, 0, 0);
}

void ensureWifiManager() {
  if (s_wm_configured) {
    return;
  }
  s_wm.setConfigPortalTimeout(config::kWifiPortalTimeoutSec);
  s_wm.setAPStaticIPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1),
                           IPAddress(255, 255, 255, 0));
  s_wm.setHostname(config::kPortalHostname);
  s_wm.setAPCallback(onConfigPortalApStarted);
  attachPortalParams(s_wm);
  s_wm_configured = true;
}

void startLanWebPortal() {
  if (!wifiLinkUp() || s_wm.getWebPortalActive() ||
      s_wm.getConfigPortalActive()) {
    return;
  }
  refreshPortalParamValues();
  WiFi.mode(WIFI_STA);
  s_wm.setConfigPortalBlocking(false);
#ifdef WM_MDNS
  MDNS.end();
  if (MDNS.begin(config::kPortalHostname)) {
    MDNS.addService("http", "tcp", 80);
  }
#endif
  s_wm.startWebPortal();
  Serial.printf("LAN config: http://%s.local or http://%s\n",
                config::kPortalHostname, WiFi.localIP().toString().c_str());
}

void stopLanWebPortal() {
  if (!s_wm.getWebPortalActive()) {
    return;
  }
  s_wm.stopWebPortal();
#ifdef WM_MDNS
  MDNS.end();
#endif
}

void prepareSta() {
  WiFi.setTxPower(kTxPower);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(WIFI_PS_NONE);
  WiFi.setAutoReconnect(true);
}

void startStaConnect(const String& ssid, const String& pass) {
  prepareSta();
  if (ssid.length() > 0) {
    WiFi.begin(ssid.c_str(), pass.c_str());
  } else {
    WiFi.begin();
  }
}

bool waitForLinkWithUi(const char* ssid_for_ui, unsigned long attempt_ms) {
  const unsigned long deadline = millis() + attempt_ms;
  while (millis() < deadline) {
    if (wifiLinkUp()) {
      return true;
    }
    bootButtonPollLongPress();
    statusScreenConnectingTick();
    delay(config::kWifiConnectingFrameMs);
  }
  return wifiLinkUp();
}

bool tryConnectWithUi(const String& ssid, const String& pass, bool show_ui) {
  if (wifiLinkUp()) {
    return true;
  }

  const char* ui_ssid = ssid.length() > 0 ? ssid.c_str() : "network";
  if (show_ui) {
    statusScreenConnectingBegin(ui_ssid);
  }

  for (uint8_t attempt = 1; attempt <= config::kWifiConnectAttempts; ++attempt) {
    if (attempt > 1) {
      Serial.printf("WiFi connect retry %u/%u\n", attempt,
                    config::kWifiConnectAttempts);
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      delay(400);
    }

    startStaConnect(ssid, pass);

    if (waitForLinkWithUi(ui_ssid, config::kWifiConnectAttemptMs)) {
      return true;
    }
  }

  return false;
}

bool connectSavedNetwork(bool show_ui) {
  wifi_mode_t mode = WIFI_MODE_NULL;
  if (esp_wifi_get_mode(&mode) != ESP_OK || mode == WIFI_MODE_NULL) {
    WiFi.mode(WIFI_STA);
    delay(50);
  }

  wifi_config_t conf = {};
  if (esp_wifi_get_config(WIFI_IF_STA, &conf) != ESP_OK) {
    return false;
  }

  if (conf.sta.ssid[0] == '\0') {
    return false;
  }

  // ESP-IDF stores the SSID in a fixed 32-byte field. A maximum-length
  // SSID has no room for a trailing NUL, so copy it to a larger buffer
  // and explicitly terminate it before constructing an Arduino String.
  char ssid_buf[sizeof(conf.sta.ssid) + 1] = {};
  memcpy(ssid_buf, conf.sta.ssid, sizeof(conf.sta.ssid));
  ssid_buf[sizeof(conf.sta.ssid)] = '\0';

  char pass_buf[sizeof(conf.sta.password) + 1] = {};
  memcpy(pass_buf, conf.sta.password, sizeof(conf.sta.password));
  pass_buf[sizeof(conf.sta.password)] = '\0';

  const String ssid(ssid_buf);
  const String pass(pass_buf);

  return tryConnectWithUi(ssid, pass, show_ui);
}

bool openConfigPortal() {
  stopLanWebPortal();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  delay(50);
  statusScreenPortal();
  s_wm.setConfigPortalBlocking(false);
  s_wm.startConfigPortal(config::kPortalApName);
  while (s_wm.getConfigPortalActive()) {
    bootButtonPollLongPress();
    if (s_wm.process()) {
      return true;
    }
    delay(10);
  }
  return wifiLinkUp();
}

}  // namespace

bool wifiShowsSetupScreenOnBoot() {
  if (s_force_config_portal) {
    return true;
  }
  Preferences prefs;
  if (!prefs.begin(kWifiPrefsNamespace, true)) {
    return false;
  }
  const bool pending = prefs.getBool(kPrefsForcePortalKey, false);
  prefs.end();
  return pending;
}

bool wifiBootButtonPressed() {
  return digitalRead(config::kBootPin) == LOW;
}

void bootButtonInit() { initBootButton(); }

bool bootButtonConsumeTap() {
  portENTER_CRITICAL(&s_boot_mux);
  const bool tap = s_boot_tap_pending;
  if (tap) {
    s_boot_tap_pending = false;
  }
  portEXIT_CRITICAL(&s_boot_mux);
  return tap;
}

void bootButtonPollLongPress() {
  if (wifiBootButtonPressed()) {
    portENTER_CRITICAL(&s_boot_mux);
    if (!s_boot_is_down) {
      s_boot_is_down = true;
      s_boot_down_ms = millis();
    }
    const unsigned long down_ms = s_boot_down_ms;
    portEXIT_CRITICAL(&s_boot_mux);

    if (!s_long_press_handled &&
        millis() - down_ms >= config::kBootResetHoldMs) {
      s_long_press_handled = true;
      Serial.println("BOOT held — resetting WiFi");
      wifiResetCredentialsAndReboot();
    }
  } else {
    portENTER_CRITICAL(&s_boot_mux);
    s_boot_is_down = false;
    portEXIT_CRITICAL(&s_boot_mux);
    s_long_press_handled = false;
  }
}

void wifiResetCredentialsAndReboot() {
  resetWifiCredentials();
  statusScreenWifiReset();
  delay(800);
  esp_restart();
}

bool wifiReconnect() {
  initBootButton();
  Serial.println("WiFi reconnecting...");
  return connectSavedNetwork(true);
}

// --- Wi-Fi status log + link statistics -------------------------------------
// One line per CHANGE, never per loop: a flapping link would otherwise fill the
// log, and the serial write blocks at 115200 -- printing at 4 Hz would perturb
// the frame budget it is supposed to be diagnosing.
//
// The disconnect REASON lives only in the event, not in WiFi.status(): reason 8
// (ASSOC_LEAVE) and reason 15 (4WAY_HANDSHAKE_TIMEOUT) look identical from
// WiFi.status() and mean completely different things, so the handler below is
// what makes the line worth reading.
//
// The counters exist in EVERY build -- the link-health heartbeat (main.cpp) and
// the MQTT diagnostics read them, and incrementing one on an event costs
// nothing. Only the per-change serial line is compiled out of the quiet build.
static bool s_wifi_log_attached = false;
static bool s_wifi_log_seen = false;
static wl_status_t s_wifi_log_status = WL_IDLE_STATUS;
static uint32_t s_wifi_log_ip = 0;
static unsigned long s_wifi_log_since_ms = 0;
static uint32_t s_wifi_drops = 0;
static uint32_t s_wifi_nudges = 0;
static volatile uint8_t s_wifi_reason = 0;
static volatile bool s_wifi_reason_fresh = false;

static void onWifiStatusEvent(arduino_event_t* event) {
  if (event != nullptr && event->event_id == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    s_wifi_reason = event->event_info.wifi_sta_disconnected.reason;
    s_wifi_reason_fresh = true;
    ++s_wifi_drops;
  }
}

const char* wifiStatusName(int status) {
  switch (status) {
    case WL_IDLE_STATUS:
      return "IDLE";
    case WL_NO_SSID_AVAIL:
      return "NO_SSID";
    case WL_SCAN_COMPLETED:
      return "SCAN_DONE";
    case WL_CONNECTED:
      return "CONNECTED";
    case WL_CONNECT_FAILED:
      return "CONNECT_FAILED";
    case WL_CONNECTION_LOST:
      return "CONNECTION_LOST";
    case WL_DISCONNECTED:
      return "DISCONNECTED";
    default:
      return "UNKNOWN";
  }
}

/** Whole IP as one word, so a DHCP renewal reads as a change too. */
static uint32_t wifiIpWord() {
  const IPAddress ip = WiFi.localIP();
  return (static_cast<uint32_t>(ip[0]) << 24) | (static_cast<uint32_t>(ip[1]) << 16) |
         (static_cast<uint32_t>(ip[2]) << 8) | static_cast<uint32_t>(ip[3]);
}

#ifdef DEBUG
/** Seconds with one decimal, as printed in the log line. */
static void formatSeconds(unsigned long ms, char* out, size_t out_len) {
  snprintf(out, out_len, "%lu.%lu s", ms / 1000UL, (ms % 1000UL) / 100UL);
}

static void logWifiStatusChange(wl_status_t status, uint32_t ip) {
  const bool known = s_wifi_log_seen;
  char since[20];
  formatSeconds(known ? millis() - s_wifi_log_since_ms : 0, since, sizeof(since));

  if (status == WL_CONNECTED) {
    if (known) {
      Serial.printf("wifi: CONNECTED after %s down, ssid '%s' ip %s rssi %d dBm, drops %lu\n",
                    since, WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                    static_cast<int>(WiFi.RSSI()),
                    static_cast<unsigned long>(s_wifi_drops));
    } else {
      Serial.printf("wifi: CONNECTED (boot), ssid '%s' ip %s rssi %d dBm\n",
                    WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                    static_cast<int>(WiFi.RSSI()));
    }
  } else {
    // Reason is only meaningful when a drop event produced it; after a failed
    // WiFi.begin() the driver may leave the previous reason in place.
    if (s_wifi_reason_fresh) {
      Serial.printf("wifi: %s after %s, reason %u (%s), drops %lu\n",
                    wifiStatusName(status), known ? since : "boot",
                    static_cast<unsigned>(s_wifi_reason),
                    WiFi.disconnectReasonName(
                        static_cast<wifi_err_reason_t>(s_wifi_reason)),
                    static_cast<unsigned long>(s_wifi_drops));
    } else {
      Serial.printf("wifi: %s after %s, drops %lu\n", wifiStatusName(status),
                    known ? since : "boot",
                    static_cast<unsigned long>(s_wifi_drops));
    }
  }

  s_wifi_reason_fresh = false;
  s_wifi_log_seen = true;
  s_wifi_log_status = status;
  s_wifi_log_ip = ip;
  s_wifi_log_since_ms = millis();
}
#endif  // DEBUG

void wifiStatusLogTick() {
  if (!s_wifi_log_attached) {
    WiFi.onEvent(onWifiStatusEvent);
    s_wifi_log_attached = true;
  }

  const wl_status_t status = WiFi.status();
  const uint32_t ip = wifiIpWord();
  if (s_wifi_log_seen && status == s_wifi_log_status && ip == s_wifi_log_ip) {
    return;
  }
#ifdef DEBUG
  logWifiStatusChange(status, ip);
#else
  // Quiet build: same state machine, no serial write.
  s_wifi_reason_fresh = false;
  s_wifi_log_seen = true;
  s_wifi_log_status = status;
  s_wifi_log_ip = ip;
  s_wifi_log_since_ms = millis();
#endif
}

uint32_t wifiDrops() { return s_wifi_drops; }
uint32_t wifiLinkNudges() { return s_wifi_nudges; }
unsigned long wifiStatusSinceMs() { return s_wifi_log_since_ms; }

/**
 * Non-blocking cure for a half-open link: WiFi.status() says CONNECTED, the path
 * does not carry data. Deliberately NOT wifiReconnect() -- that one blocks for up
 * to 45 s inside delay() and drops the radio to WIFI_OFF between attempts, which
 * kills the driver's own reassociation. This keeps the radio on and the
 * credentials in place and only asks the driver to associate again, so the render
 * loop keeps running while it happens.
 */
bool wifiLinkNudge() {
  ++s_wifi_nudges;
  WiFi.disconnect(false, false);  // keep radio on, keep stored credentials
  WiFi.reconnect();
  return true;
}

void wifiLoop() {
  wifiStatusLogTick();
  ensureWifiManager();
  if (wifiLinkUp()) {
    if (!s_wm.getWebPortalActive() && !s_wm.getConfigPortalActive()) {
      startLanWebPortal();
    }
    if (s_wm.getWebPortalActive() || s_wm.getConfigPortalActive()) {
      bootButtonPollLongPress();
      s_wm.process();
    }
  } else {
    stopLanWebPortal();
  }
}

bool wifiSetupConnect() {
  initBootButton();
  ensureWifiManager();

  const bool force_portal = consumeForceConfigPortal();
  WiFi.setAutoReconnect(false);

  if (force_portal) {
    eraseWifiCredentials();
    WiFi.mode(WIFI_OFF);
    delay(100);
  }

  if (force_portal) {
    Serial.println("Opening WiFi setup portal (after reset)");
    if (openConfigPortal() && wifiLinkUp()) {
      WiFi.setAutoReconnect(true);
      Serial.printf("Connected: %s  IP %s\n", WiFi.SSID().c_str(),
                    WiFi.localIP().toString().c_str());
      return true;
    }
    Serial.println("WiFi connection failed");
    statusScreenConnectFailed();
    return false;
  }

  Serial.println("Connecting to WiFi (portal opens if needed)...");

  if (wifiLinkUp()) {
    WiFi.setAutoReconnect(true);
    Serial.printf("Connected: %s  IP %s\n", WiFi.SSID().c_str(),
                  WiFi.localIP().toString().c_str());
    return true;
  }

  if (storedWifiCredentials() && connectSavedNetwork(true)) {
    WiFi.setAutoReconnect(true);
    Serial.printf("Connected: %s  IP %s\n", WiFi.SSID().c_str(),
                  WiFi.localIP().toString().c_str());
    return true;
  }

  if (storedWifiCredentials()) {
    Serial.println("Saved WiFi could not connect — opening setup portal");
  } else {
    Serial.println("No saved WiFi — opening setup portal");
  }

  if (openConfigPortal() && wifiLinkUp()) {
    WiFi.setAutoReconnect(true);
    Serial.printf("Connected: %s  IP %s\n", WiFi.SSID().c_str(),
                  WiFi.localIP().toString().c_str());
    return true;
  }

  Serial.println("WiFi connection failed");
  statusScreenConnectFailed();
  return false;
}
