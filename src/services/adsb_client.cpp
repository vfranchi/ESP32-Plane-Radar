#include "services/adsb_client.h"
#include "services/link_watchdog.h"

#include <esp_heap_caps.h>
#include "services/nearest_aircraft.h"

#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>

#include <ArduinoJson.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include <cctype>
#include <cstring>

#include "config.h"
#include "services/fa_client.h"
#include "services/fa_route.h"
#include "services/opensky.h"
#include "services/opensky_fallback.h"
#include "services/wall_clock.h"
#include "services/http_body_framing.h"
#include "ui/altitude_color.h"

namespace services::adsb {

namespace {

constexpr char kApiBase[] = "https://opendata.adsb.fi/api/v3/lat/";
// v2 only: the callsign/hex lookup paths do not exist under v3 (v3 answers 400, and an
// invalid request still counts against the feed's rate limit).
constexpr char kApiTargetBase[] = "https://opendata.adsb.fi/api/v2/";
constexpr float kKmPerNm = 1.852f;
constexpr int kConnectTimeoutMs = 5000;  // TLS handshake needs room
constexpr unsigned long kRequestTimeoutMs = 6000;

Aircraft s_aircraft[kMaxAircraft];
size_t s_aircraft_count = 0;
unsigned long s_last_update_ms = 0;
PollFn s_poll_fn = nullptr;
SemaphoreHandle_t s_mutex = nullptr;
// Set for the whole of fetchUpdate(), cleared on every return path.
volatile bool s_fetch_active = false;
// Wall clock the in-flight fetch started at; 0 when idle.
volatile unsigned long s_fetch_start_ms = 0;
// Set by requestFetchAbort() to break the in-flight fetch out of its waits.
volatile bool s_fetch_abort = false;

// Link health, fed by the two poll entry points. A non-positive HTTP code means
// the request never made it through the socket/TLS layer -- the only signature a
// half-open link leaves behind, because WiFi.status() keeps saying CONNECTED.
// A real HTTP error (404, 429, 500) came back over a working link, so it CLEARS
// the streak instead of escalating: a rate limit must never reboot the board.
volatile uint16_t s_link_fail_streak = 0;
volatile uint32_t s_link_ok_count = 0;

static void noteLinkResult(bool ok, int http_code) {
  if (ok) {
    s_link_fail_streak = 0;
    ++s_link_ok_count;
    return;
  }
  if (services::link::isLinkFailureCode(http_code)) {
    if (s_link_fail_streak < 0xFFFF) {
      ++s_link_fail_streak;
    }
  } else {
    s_link_fail_streak = 0;
  }
}

// The one TLS session, shared by the area fetch and the target lookup: both are on
// opendata.adsb.fi, so a second session would only buy a second pair of 16 KB mbedtls
// record buffers this board cannot afford. Namespace scope, not function scope, because
// HTTPClient's destructor calls _client->stop() without consulting _reuse -- a per-call
// instance silently tore the session down and made every poll re-handshake.
WiFiClientSecure s_client;
HTTPClient s_http;

// Follow mode: the tracked aircraft gets its own slot so following one flight never
// disturbs the surrounding traffic. Same lock as the area list.
Aircraft s_target{};
bool s_target_valid = false;
unsigned long s_target_update_ms = 0;
/** The fix above came from the OpenSky fallback, not from the feed. */
bool s_target_from_fallback = false;
/**
 * How long a fallback fix stays authoritative while the feed keeps missing the flight.
 * The fallback asks at most every 300 s (CreditBudget::max_s), so a hold shorter than that
 * would blank the panel between two perfectly good answers.
 */
constexpr unsigned long kFallbackHoldMs = 360000UL;

/** Marks the fetch in flight and guarantees the clear on any early return. */
struct FetchInProgressGuard {
  FetchInProgressGuard() {
    s_fetch_abort = false;
    s_fetch_start_ms = millis();
    s_fetch_active = true;
  }
  ~FetchInProgressGuard() {
    s_fetch_active = false;
    s_fetch_start_ms = 0;
  }
};

/**
 * Re-checked at every wait point of the fetch. Either the watchdog asked us to
 * give up, or the station dropped its link mid-request -- and a fetch with no
 * link can only burn time getting nowhere.
 */
/** Whether the poll that just ran found the TLS socket already open. The signal
 *  that separates "connection reused" from "handshook again" in the serial log. */
bool s_socket_reused = false;

bool fetchShouldStop() {
  return s_fetch_abort || WiFi.status() != WL_CONNECTED;
}

/** Nearest aircraft as of the last fetch, for the MQTT telemetry. */
NearestAircraft s_nearest{};

/** Publish parsed aircraft to the shared buffer atomically. */
void publish(const Aircraft* src, size_t count, double lat0, double lon0) {
  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  for (size_t i = 0; i < count; ++i) {
    s_aircraft[i] = src[i];
  }
  s_aircraft_count = count;
  s_last_update_ms = millis();  // base time for dead-reckoning
  // Computed here, where the list is already under the lock: the MQTT task used
  // to do it from a copy of the list, and that 3.3 KB malloc per publish was
  // what starved the TLS handshake.
  s_nearest = findNearest(s_aircraft, count, lat0, lon0);
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }
}


void pollNetwork() {
  if (s_poll_fn != nullptr) {
    s_poll_fn();
  }
}

int performGetWithPoll(HTTPClient& http) {
  http.setConnectTimeout(kConnectTimeoutMs);
  const unsigned long deadline = millis() + kRequestTimeoutMs;
  while (millis() < deadline && !fetchShouldStop()) {
    pollNetwork();
    const int code = http.GET();
    if (code > 0) {
      return code;
    }
    if (code != HTTPC_ERROR_CONNECTION_REFUSED &&
        code != HTTPC_ERROR_NOT_CONNECTED) {
      return code;
    }
    delay(5);
  }
  return HTTPC_ERROR_READ_TIMEOUT;
}

/**
 * Pumps the socket one byte at a time, in blocks, without buffering the whole
 * response.
 *
 * Each refill runs the network poll callback, which is why HTTPClient's own
 * body readers (getString/writeToStream) can't be used here -- they block
 * without giving the fetch task a chance to poll. That also means they can't
 * de-chunk for us, so the wire image comes out raw and BodyFramer unwraps it.
 *
 * Where the body ends is BodyFramer's business, not this class's: it stops
 * pulling at the right byte. Reading a little past that point into buffer_ is
 * harmless while the connection is torn down after every fetch.
 */
class PollingSocketSource {
 public:
  PollingSocketSource(HTTPClient& http, WiFiClient& stream,
                      unsigned long deadline)
      : http_(&http), stream_(&stream), deadline_(deadline) {}

  /** Next raw byte, or -1 once the socket closes or the deadline passes. */
  int read() {
    if (pos_ >= len_ && !refill()) {
      return -1;
    }
    return static_cast<unsigned char>(buffer_[pos_++]);
  }

 private:
  bool refill() {
    pos_ = 0;
    len_ = 0;
    while (millis() < deadline_ && !fetchShouldStop()) {
      pollNetwork();
      const int available = stream_->available();
      if (available > 0) {
        const int to_read = available > static_cast<int>(sizeof(buffer_))
                                ? static_cast<int>(sizeof(buffer_))
                                : available;
        const int read_bytes = stream_->readBytes(buffer_, to_read);
        if (read_bytes > 0) {
          len_ = static_cast<size_t>(read_bytes);
          return true;
        }
      }
      if (!http_->connected() && stream_->available() <= 0) {
        break;  // server closed and the socket is drained
      }
      delay(1);
    }
    return false;
  }

  HTTPClient* http_;
  WiFiClient* stream_;
  unsigned long deadline_;
  char buffer_[512];
  size_t pos_ = 0;
  size_t len_ = 0;
};

using BodyReader = services::http::BodyFramer<PollingSocketSource>;

float kmToNauticalMiles(float km) { return km / kKmPerNm; }

bool readJsonFloat(const JsonObject& obj, const char* key, float* out) {
  if (obj[key].is<float>() || obj[key].is<double>() || obj[key].is<int>()) {
    *out = obj[key].as<float>();
    return true;
  }
  return false;
}

float pickNoseHeading(const JsonObject& plane) {
  float v = 0.0f;
  if (readJsonFloat(plane, "true_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "mag_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "track", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "dir", &v)) {
    return v;
  }
  return 0.0f;
}

float pickTrackHeading(const JsonObject& plane, bool* valid) {
  float v = 0.0f;
  if (readJsonFloat(plane, "track", &v)) {
    *valid = true;
    return v;
  }
  if (readJsonFloat(plane, "true_heading", &v)) {
    *valid = true;
    return v;
  }
  if (readJsonFloat(plane, "mag_heading", &v)) {
    *valid = true;
    return v;
  }
  if (readJsonFloat(plane, "dir", &v)) {
    *valid = true;
    return v;
  }
  *valid = false;
  return 0.0f;
}

float pickGroundSpeed(const JsonObject& plane) {
  float v = 0.0f;
  if (readJsonFloat(plane, "gs", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "tas", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "ias", &v)) {
    return v;
  }
  return 0.0f;
}

/**
 * Below this altitude (ft) an airframe counts as being on the ground even when the feed did
 * not say so, because some receivers report a taxiing aircraft as "0 ft" instead of "ground".
 */
constexpr float kOnGroundAltFt = 100.0f;

/**
 * Area-list ground filter: literal "ground" only, so an apron aircraft reported as "0 ft" is
 * still drawn as traffic. Deliberately narrower than the followed-flight rule above, which
 * must not call a taxiing airframe "live".
 */
bool isOnGround(const JsonObject& plane) {
  if (!plane["alt_baro"].is<const char*>()) {
    return false;
  }
  return strcmp(plane["alt_baro"].as<const char*>(), "ground") == 0;
}

void copyJsonStringTrimmed(const JsonObject& obj, const char* key, char* out,
                           size_t out_len) {
  out[0] = '\0';
  if (out_len == 0 || !obj[key].is<const char*>()) {
    return;
  }
  const char* s = obj[key].as<const char*>();
  size_t n = strnlen(s, out_len - 1);
  while (n > 0 && s[n - 1] == ' ') {
    --n;
  }
  memcpy(out, s, n);
  out[n] = '\0';
}

void formatAltitudeTag(const JsonObject& plane, char* out, size_t out_len,
                       bool* on_ground, uint16_t* out_alt_ft) {
  out[0] = '\0';
  if (on_ground != nullptr) {
    *on_ground = false;
  }
  if (out_alt_ft != nullptr) {
    // "ground" and a missing field are both "no altitude number": drawn neutral.
    *out_alt_ft = ui::altitude::kUnknownAltFt;
  }
  if (out_len == 0) {
    return;
  }

  if (plane["alt_baro"].is<const char*>()) {
    const char* s = plane["alt_baro"].as<const char*>();
    if (strcmp(s, "ground") == 0) {
      strncpy(out, "GND", out_len - 1);
      out[out_len - 1] = '\0';
      if (on_ground != nullptr) {
        *on_ground = true;
      }
      return;
    }
  }

  float alt = 0.0f;
  if (readJsonFloat(plane, "alt_baro", &alt) ||
      readJsonFloat(plane, "alt_geom", &alt)) {
    const int alt_int = static_cast<int>(lroundf(alt));
    snprintf(out, out_len, "%d ft", alt_int);
    if (out_alt_ft != nullptr) {
      // Clamp into the 16-bit field; the colour only cares which step it lands in.
      if (alt_int < 0) {
        *out_alt_ft = 0;
      } else if (alt_int > 60000) {
        *out_alt_ft = 60000;
      } else {
        *out_alt_ft = static_cast<uint16_t>(alt_int);
      }
    }
    // "0 ft" from a receiver that does not send the "ground" token is still the apron.
    if (on_ground != nullptr && alt < kOnGroundAltFt) {
      *on_ground = true;
    }
  }
}

/**
 * Private / general aviation: emitter category A1 (light) or A2 (small). Many
 * transponders report no category at all, so fall back to the callsign -- an
 * N-number (N + digit) is a US registration, which a light airframe broadcasts
 * as its callsign.
 */
bool isPrivateAircraft(const JsonObject& plane, const char* callsign) {
  if (plane["category"].is<const char*>()) {
    const char* c = plane["category"].as<const char*>();
    return strcmp(c, "A1") == 0 || strcmp(c, "A2") == 0;
  }
  return callsign[0] == 'N' && isdigit(static_cast<unsigned char>(callsign[1]));
}

/**
 * Rotorcraft: emitter category A7. No fallback -- a helicopter that reports no
 * category is indistinguishable from a fixed wing here, and a type-code table
 * would be a guess dressed up as data.
 */
bool isHelicopterAircraft(const JsonObject& plane) {
  return plane["category"].is<const char*>() &&
         strcmp(plane["category"].as<const char*>(), "A7") == 0;
}

void fillTagFields(Aircraft* ac, const JsonObject& plane) {
  copyJsonStringTrimmed(plane, "flight", ac->callsign, sizeof(ac->callsign));
  copyJsonStringTrimmed(plane, "hex", ac->hex, sizeof(ac->hex));
  // Lowercase: OpenSky's icao24 is lowercase, the feed's hex may be either, and the
  // fallback compares them as strings.
  for (char* p = ac->hex; *p != '\0'; ++p) {
    if (*p >= 'A' && *p <= 'F') {
      *p = static_cast<char>(*p - 'A' + 'a');
    }
  }
  ac->hex_valid = ac->hex[0] != '\0';
  if (ac->callsign[0] == '\0') {
    copyJsonStringTrimmed(plane, "hex", ac->callsign, sizeof(ac->callsign));
  }

  copyJsonStringTrimmed(plane, "t", ac->type, sizeof(ac->type));
  // The tail number: the FlightAware route lookup needs it for a hex target, because
  // AeroAPI takes a registration and not an ICAO address.
  copyJsonStringTrimmed(plane, "r", ac->registration, sizeof(ac->registration));
  formatAltitudeTag(plane, ac->alt, sizeof(ac->alt), &ac->on_ground, &ac->alt_ft);
  ac->is_private = isPrivateAircraft(plane, ac->callsign);
  ac->is_helicopter = isHelicopterAircraft(plane);
}

/**
 * Fill one Aircraft from a feed entry.
 *
 * Applies no ground filter: the caller decides, because the area list skips parked
 * aircraft while follow mode must still see a flight sitting on the apron.
 */
bool fillAircraft(const JsonObject& plane, Aircraft* ac) {
  if (!plane["lat"].is<float>() || !plane["lon"].is<float>()) {
    return false;
  }
  ac->lat = plane["lat"].as<float>();
  ac->lon = plane["lon"].as<float>();
  ac->nose_deg = pickNoseHeading(plane);
  ac->track_deg = pickTrackHeading(plane, &ac->track_valid);
  ac->gs_knots = pickGroundSpeed(plane);

  // seen_pos: seconds since this position was measured. Used as the dead-reckoning age
  // offset, capped so a very stale fix is not flung far.
  float seen_pos = 0.0f;
  readJsonFloat(plane, "seen_pos", &seen_pos);
  if (seen_pos < 0.0f) seen_pos = 0.0f;
  if (seen_pos > 30.0f) seen_pos = 30.0f;
  ac->pos_age_ms = static_cast<uint32_t>(seen_pos * 1000.0f);

  fillTagFields(ac, plane);
  return true;
}

}  // namespace

const NearestAircraft& nearest() { return s_nearest; }

void init() {
  if (s_mutex == nullptr) {
    s_mutex = xSemaphoreCreateMutex();
  }
}

void setPollFn(PollFn fn) { s_poll_fn = fn; }

size_t aircraftCount() { return s_aircraft_count; }

const Aircraft* aircraftList() { return s_aircraft; }

unsigned long lastUpdateMs() { return s_last_update_ms; }

bool fetchInProgress() { return s_fetch_active; }

unsigned long fetchElapsedMs() {
  return s_fetch_active ? millis() - s_fetch_start_ms : 0;
}

void requestFetchAbort() { s_fetch_abort = true; }

size_t snapshotAircraft(Aircraft* out, size_t max_out,
                        unsigned long* out_last_update_ms) {
  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  const size_t count =
      s_aircraft_count < max_out ? s_aircraft_count : max_out;
  for (size_t i = 0; i < count; ++i) {
    out[i] = s_aircraft[i];
  }
  if (out_last_update_ms != nullptr) {
    *out_last_update_ms = s_last_update_ms;
  }
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }
  return count;
}

/**
 * GET `url` and stream-parse it into `doc` through `filter`, over an existing TLS session.
 *
 * The session is passed in rather than owned here: the feed keeps one connection alive
 * between polls (the handshake costs ~1 s of CPU on this chip -- measured 899-1140 ms on
 * the device against 10 ms from a LAN host), while a one-shot lookup on another host
 * passes its own transient pair, whose destructor frees the 2x16 KB mbedTLS record
 * buffers on return.
 */
bool getJsonDocument(WiFiClientSecure& client, HTTPClient& http, const String& url,
                     const char* tag, JsonDocument& doc, const JsonDocument& filter,
                     bool keep_alive, bool* out_socket_reused,
                     const char* header_name = nullptr,
                     const char* header_value = nullptr,
                     int* out_http_code = nullptr) {
  client.setInsecure();
  if (out_socket_reused != nullptr) {
    *out_socket_reused = client.connected();
  }

  if (!http.begin(client, url)) {
    Serial.printf("%s: http.begin failed\n", tag);
    return false;
  }
  // Only with this does HTTPClient::disconnect() keep the socket open instead of
  // calling _client->stop() -- end() consult its _reuse flag, the destructor does not.
  http.setReuse(keep_alive);
  if (header_name != nullptr && header_value != nullptr) {
    http.addHeader(header_name, header_value);
  }

  // HTTPClient only records a header in the collected set when it is asked for up front;
  // _transferEncoding itself is private. Date is collected because it is the only wall
  // clock a route lookup gets on this board.
  static const char* kWantedHeaders[] = {"Transfer-Encoding", "Date",
                                         "X-Rate-Limit-Remaining",
                                         "X-Rate-Limit-Retry-After-Seconds"};
  http.collectHeaders(kWantedHeaders, 4);
  http.setTimeout(kRequestTimeoutMs);

  const int code = performGetWithPoll(http);
  if (out_http_code != nullptr) {
    *out_http_code = code;
  }
  if (code != HTTP_CODE_OK) {
    if (fetchShouldStop()) {
      Serial.printf("%s: fetch abandoned (abort or link lost)\n", tag);
    } else {
      Serial.printf("%s: HTTP %d\n", tag, code);
    }
    http.end();
    return false;
  }

  WiFiClient* stream = http.getStreamPtr();
  if (stream == nullptr) {
    Serial.printf("%s: no response stream\n", tag);
    http.end();
    return false;
  }

  // On HTTP/1.1 the CDN answers with Transfer-Encoding: chunked, and getStreamPtr()
  // hands back the raw socket -- chunk sizes and all. BodyFramer strips that back off.
  const services::http::BodyFraming framing =
      http.header("Transfer-Encoding").equalsIgnoreCase("chunked")
          ? services::http::BodyFraming::kChunked
          : services::http::BodyFraming::kIdentity;

  PollingSocketSource source(http, *stream, millis() + kRequestTimeoutMs);
  BodyReader body(source, framing, http.getSize());
  const DeserializationError err =
      deserializeJson(doc, body, DeserializationOption::Filter(filter));
  // Read off the terminating chunk the parser stopped short of, so the socket sits at
  // the end of the message. That is what makes reuse possible at all.
  body.drain();
  http.end();

  if (err) {
    if (fetchShouldStop()) {
      Serial.printf("%s: fetch abandoned (abort or link lost)\n", tag);
    } else if (body.framingError()) {
      Serial.printf("%s: malformed chunked body\n", tag);
    } else if (body.bytesRead() == 0) {
      Serial.printf("%s: empty response\n", tag);
    } else {
      Serial.printf("%s: JSON parse error: %s\n", tag, err.c_str());
    }
    return false;
  }
  return true;
}

bool fetchUpdate(double center_lat, double center_lon, float fetch_radius_km) {
  const FetchInProgressGuard fetch_guard;
  const float dist_nm = kmToNauticalMiles(fetch_radius_km);

  String url = kApiBase;
  url += String(center_lat, 6);
  url += "/lon/";
  url += String(center_lon, 6);
  url += "/dist/";
  url += String(dist_nm, 1);

  // Keep only the fields we render; the rest never reaches RAM.
  JsonDocument filter;
  JsonObject f = filter["ac"].add<JsonObject>();
  for (const char* key :
       {"lat", "lon", "true_heading", "mag_heading", "track", "dir", "gs",
        "tas", "ias", "alt_baro", "alt_geom", "seen_pos", "flight", "hex", "t",
        "r", "category"}) {
    f[key] = true;
  }

  JsonDocument doc;
  int http_code = 0;
  if (!getJsonDocument(s_client, s_http, url, "adsb", doc, filter, /*keep_alive=*/true,
                       &s_socket_reused, nullptr, nullptr, &http_code)) {
    noteLinkResult(false, http_code);
    return false;
  }
  noteLinkResult(true, http_code);
  // Every response carries Date: that is the board's only clock.
  services::clock::setFromHttpDate(s_http.header("Date").c_str(), millis());

  // Parse into a local buffer, then publish atomically so a reader on another
  // thread never sees a half-updated list.
  Aircraft parsed[kMaxAircraft];
  size_t n = 0;
  JsonArray ac = doc["ac"].as<JsonArray>();
  if (!ac.isNull()) {
    for (JsonObject plane : ac) {
      if (n >= kMaxAircraft) {
        break;
      }
      if (isOnGround(plane) && !config::kAdsbShowGroundAircraft) {
        continue;
      }
      if (fillAircraft(plane, &parsed[n])) {
        ++n;
      }
    }
  }

  publish(parsed, n, center_lat, center_lon);
  // heap/largest block after every fetch: this board runs within a few KB of
  // failing the next TLS handshake, and the number that predicts it is the
  // largest free block, not the free heap.
  Serial.printf("adsb: %u aircraft heap %u free of %u, largest block %u, sock %u\n",
                static_cast<unsigned>(n),
                static_cast<unsigned>(ESP.getFreeHeap()),
                static_cast<unsigned>(ESP.getHeapSize()),
                static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)),
                static_cast<unsigned>(s_socket_reused));
  return true;
}

unsigned long targetUpdateMs() { return s_target_update_ms; }

bool targetFromFallback() { return s_target_from_fallback; }

uint16_t linkFailStreak() { return s_link_fail_streak; }
uint32_t linkOkCount() { return s_link_ok_count; }
void clearLinkFailStreak() { s_link_fail_streak = 0; }

bool targetValid() {
  bool valid = false;
  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  valid = s_target_valid;
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }
  return valid;
}

bool targetSnapshot(Aircraft* out) {
  if (out == nullptr) {
    return false;
  }
  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  const bool valid = s_target_valid;
  if (valid) {
    *out = s_target;
  }
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }
  return valid;
}

bool fetchTarget(const char* id, bool is_hex) {
  // Never build a request that can only be invalid: the feed counts 400/404 against the
  // rate limit, and a blank target means follow mode is off.
  if (id == nullptr || id[0] == '\0') {
    return false;
  }
  const FetchInProgressGuard fetch_guard;  // the watchdog ladder covers this lookup too

  String url = kApiTargetBase;
  url += is_hex ? "hex/" : "callsign/";
  url += id;

  // Same fields as the area fetch, so track_valid/pos_age_ms keep their meaning.
  JsonDocument filter;
  JsonObject f = filter["ac"].add<JsonObject>();
  for (const char* key :
       {"lat", "lon", "true_heading", "mag_heading", "track", "dir", "gs", "tas",
        "ias", "alt_baro", "alt_geom", "seen_pos", "flight", "hex", "t",
        "r", "category"}) {
    f[key] = true;
  }

  JsonDocument doc;
  int http_code = 0;
  if (!getJsonDocument(s_client, s_http, url, "adsb-target", doc, filter,
                       /*keep_alive=*/true, nullptr, nullptr, nullptr, &http_code)) {
    noteLinkResult(false, http_code);
    return false;  // the request itself failed; the caller keeps the previous state
  }
  noteLinkResult(true, http_code);
  services::clock::setFromHttpDate(s_http.header("Date").c_str(), millis());

  Aircraft found{};
  bool have = false;
  JsonArray ac = doc["ac"].as<JsonArray>();
  if (!ac.isNull()) {
    for (JsonObject plane : ac) {
      Aircraft candidate{};
      if (!fillAircraft(plane, &candidate)) {
        continue;
      }
      const bool airborne = !isOnGround(plane);
      if (have && !airborne) {
        continue;  // a reused callsign: keep the airborne airframe
      }
      found = candidate;
      have = true;
      if (airborne) {
        break;
      }
    }
  }

  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  // A miss is not "no aircraft" when the fallback just supplied one: hold it while it is
  // fresh, so the panel keeps dead-reckoning instead of flipping to LANDED between two
  // fallback requests.
  const bool hold_fallback =
      !have && s_target_from_fallback && (millis() - s_target_update_ms) < kFallbackHoldMs;
  s_target_valid = have || hold_fallback;
  if (have) {
    s_target = found;
    s_target_from_fallback = false;
    // The followed aircraft's own base time: the area list has its own, because the two
    // are refreshed at different rates.
    s_target_update_ms = millis();
  }
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }

  // "not in feed" is a state (the flight is not being tracked right now), not a failure.
  Serial.printf("adsb: target %s %s\n", id, have ? "found" : "not in feed");
  return true;
}

void setTargetFromFallback(const Aircraft& fix) {
  if (s_mutex != nullptr) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
  }
  if (!s_target_valid) {
    // Never seen by the feed (a hex typed straight into the portal): there is no identity
    // to inherit, so the address doubles as the callsign, as the feed path does.
    s_target = Aircraft{};
  }
  s_target.lat = fix.lat;
  s_target.lon = fix.lon;
  s_target.nose_deg = fix.nose_deg;
  s_target.track_deg = fix.track_deg;
  s_target.track_valid = fix.track_valid;
  s_target.on_ground = fix.on_ground;
  s_target.gs_knots = fix.gs_knots;
  s_target.pos_age_ms = fix.pos_age_ms;
  memcpy(s_target.alt, fix.alt, sizeof(s_target.alt));
  s_target.alt_ft = fix.alt_ft;
  if (s_target.callsign[0] == '\0' && fix.callsign[0] != '\0') {
    strncpy(s_target.callsign, fix.callsign, sizeof(s_target.callsign) - 1);
  }
  s_target_valid = true;
  s_target_from_fallback = true;
  s_target_update_ms = millis();
  if (s_mutex != nullptr) {
    xSemaphoreGive(s_mutex);
  }
}

void releaseKeepAlive() {
  s_http.end();
  s_client.stop();
}

}  // namespace services::adsb

// --- FlightAware AeroAPI route lookup ---------------------------------------------
//
// Deliberately in this translation unit: everything a one-shot lookup on a foreign host
// needs is already here -- the chunked-body framing, the abort/poll hooks that keep the
// fetch task responsive, and the keep-alive session it must release to win the ~50 KB a
// second TLS handshake takes. A second copy of that machinery is how the two copies
// drift apart.
namespace services::fa {
namespace {

constexpr char kFaApiBase[] = "https://aeroapi.flightaware.com/aeroapi/flights/";
/**
 * Largest free block needed before a second (transient) TLS handshake is attempted.
 *
 * 36 KB, not the 40 KB this used to demand: with the 57.6 KB frame sprite alive the block
 * idles at 40 948 B and that missed the old floor by twelve bytes, so the route was skipped
 * forever. The handshake itself needs the two 16 KB mbedTLS record buffers; 36 KB is the
 * measured floor that still fits them, and the post-handshake log proves the cost.
 */
constexpr size_t kFaHandshakeMinBlock = 36 * 1024;
/** The API answers with ~14 days of legs; more than this cannot change the pick. */
constexpr size_t kFaMaxCandidates = 8;

/**
 * A wrong or revoked key is not worth eight more requests a day: disable the lookup for
 * the rest of the session (a reboot or a new key clears it).
 */
bool s_key_rejected = false;

/** Epoch seconds of an ISO8601 field, 0 when absent or unparsable. */
long isoEpoch(const JsonObject& flight, const char* key) {
  if (!flight[key].is<const char*>()) {
    return 0;
  }
  return epochFromIso(flight[key].as<const char*>());
}

/** Copy an airport code, IATA first, ICAO second; empty when the API knows neither. */
void copyAirportCode(const JsonObject& airport, char* out) {
  out[0] = '\0';
  const char* src = nullptr;
  if (airport["code_iata"].is<const char*>()) {
    src = airport["code_iata"].as<const char*>();
  } else if (airport["code_icao"].is<const char*>()) {
    src = airport["code_icao"].as<const char*>();
  }
  if (src == nullptr) {
    return;
  }
  size_t w = 0;
  for (const char* c = src; *c != '\0' && w + 1 < kCodeLen; ++c) {
    out[w++] = (*c >= 'a' && *c <= 'z') ? static_cast<char>(*c - 'a' + 'A') : *c;
  }
  out[w] = '\0';
}

}  // namespace

bool lookupRoute(const char* ident, bool is_registration, RouteResult* out) {
  if (out == nullptr) {
    return false;
  }
  *out = RouteResult{};
  if (ident == nullptr || ident[0] == '\0') {
    return false;  // an empty ident can only produce an invalid request
  }
  // Not an attempt: the caller must not back off for a key that is not configured.
  // Logged, because the alternative is a silent dead route: the panel simply never gets
  // origin/destination and nothing in the serial says why.
  if (!keyPresent()) {
    Serial.println("fa: no AeroAPI key in NVS -- route lookup skipped");
    return false;
  }
  if (s_key_rejected) {
    Serial.println("fa: key was rejected earlier this session -- lookup skipped");
    return false;
  }
  out->attempted = true;

  // AeroAPI is not the feed's host, so this pays its own TLS handshake -- and two live
  // TLS contexts do not fit next to the 57.6 KB frame sprite. Drop the feed's keep-alive
  // first, always: the next feed poll re-handshakes (measured ~1 s of CPU, invisible at a
  // 5 s cadence), and leaving it alive cost this lookup a read timeout on the bench.
  {
    const size_t before = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    services::adsb::releaseKeepAlive();
    delay(50);  // let the socket teardown return its record buffers
    const size_t after = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    Serial.printf("fa: released the keep-alive, block %u -> %u (floor %u)\n",
                  static_cast<unsigned>(before), static_cast<unsigned>(after),
                  static_cast<unsigned>(kFaHandshakeMinBlock));
    // Flagged before any return: the caller has to tell "the heap said not now" from
    // "the API answered", because only the second one deserves the long backoff.
    out->low_block = true;
    if (after < kFaHandshakeMinBlock) {
      Serial.println("fa: still no room for a handshake, route left unknown");
      return false;
    }
  }

  // ident_type matters: by default AeroAPI reads the ident as a registration when it can,
  // so a callsign sent without it can resolve to nothing at all.
  String url = kFaApiBase;
  url += ident;
  url += is_registration ? "?ident_type=registration&max_pages=1"
                         : "?ident_type=designator&max_pages=1";

  JsonDocument filter;
  JsonObject leg = filter["flights"].add<JsonObject>();
  for (const char* key :
       {"scheduled_out", "estimated_out", "actual_out", "scheduled_off", "estimated_off",
        "actual_off", "scheduled_on", "estimated_on", "actual_on", "scheduled_in",
        "estimated_in", "actual_in", "cancelled", "diverted"}) {
    leg[key] = true;
  }
  JsonObject origin_filter = leg["origin"].to<JsonObject>();
  origin_filter["code_iata"] = true;
  origin_filter["code_icao"] = true;
  JsonObject dest_filter = leg["destination"].to<JsonObject>();
  dest_filter["code_iata"] = true;
  dest_filter["code_icao"] = true;

  // Function-local session on purpose: its teardown below frees the two 16 KB mbedTLS
  // record buffers before the next feed poll needs them.
  WiFiClientSecure client;
  HTTPClient http;
  JsonDocument doc;
  int http_code = 0;
  const bool answered = services::adsb::getJsonDocument(
      client, http, url, "fa", doc, filter, /*keep_alive=*/false,
      /*out_socket_reused=*/nullptr, "x-apikey", apiKey(), &http_code);
  // The clock is the point of the request: take it even when the body was unusable.
  out->clock_epoch = epochFromHttpDate(http.header("Date").c_str());
  http.end();
  client.stop();

  if (!answered) {
    if (http_code == 401 || http_code == 403) {
      s_key_rejected = true;
      Serial.println("fa: key rejected (401/403) -- no more route lookups this session");
    }
    return false;
  }
  if (out->clock_epoch <= 0) {
    Serial.println("fa: no usable Date header, route left unknown");
    return false;
  }

  JsonArray flights = doc["flights"].as<JsonArray>();
  if (flights.isNull()) {
    Serial.println("fa: no flights in the response");
    return false;
  }
  Candidate candidates[kFaMaxCandidates];
  size_t count = 0;
  for (JsonObject flight : flights) {
    if (count >= kFaMaxCandidates) {
      break;
    }
    Candidate& c = candidates[count++];
    c.scheduled_out = isoEpoch(flight, "scheduled_out");
    c.estimated_out = isoEpoch(flight, "estimated_out");
    c.actual_out = isoEpoch(flight, "actual_out");
    c.scheduled_off = isoEpoch(flight, "scheduled_off");
    c.estimated_off = isoEpoch(flight, "estimated_off");
    c.actual_off = isoEpoch(flight, "actual_off");
    c.scheduled_on = isoEpoch(flight, "scheduled_on");
    c.estimated_on = isoEpoch(flight, "estimated_on");
    c.actual_on = isoEpoch(flight, "actual_on");
    c.scheduled_in = isoEpoch(flight, "scheduled_in");
    c.estimated_in = isoEpoch(flight, "estimated_in");
    c.actual_in = isoEpoch(flight, "actual_in");
    c.cancelled = flight["cancelled"].as<bool>();
    c.diverted = flight["diverted"].as<bool>();
  }

  const int picked = pickFlight(candidates, count, out->clock_epoch);
  if (picked < 0) {
    Serial.printf("fa: %u legs, none covers now\n", static_cast<unsigned>(count));
    return false;
  }
  JsonObject flight = flights[picked];
  copyAirportCode(flight["origin"], out->origin);
  copyAirportCode(flight["destination"], out->dest);
  out->arrival_epoch = arrivalEpoch(candidates[picked]);
  out->found = out->origin[0] != '\0' && out->dest[0] != '\0';

  Serial.printf("fa: %s %s > %s, arrival %s, largest block %u\n", ident,
                out->origin[0] != '\0' ? out->origin : "?",
                out->dest[0] != '\0' ? out->dest : "?",
                out->arrival_epoch != 0 ? "known" : "unknown",
                static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
  return out->found;
}

}  // namespace services::fa

// --- OpenSky fallback for the followed flight -------------------------------------
//
// In this translation unit for the same reason the FlightAware lookup is: it reuses the
// chunked-body framing, the abort/poll hooks and the keep-alive it must not disturb.
// One credit per call, and only ever for the aircraft the user is following.
namespace services::open_sky {
namespace {

constexpr char kOsApiBase[] = "https://opensky-network.org/api/states/all?icao24=";
/** Backoff before the first response tells us the tier: assume the worst (anonymous). */
constexpr unsigned long kUnknownBackoffMs = 60000UL;
/** Nothing is worth asking faster than the feed itself. */
constexpr unsigned long kMinBackoffMs = 5000UL;

CreditBudget s_budget;
unsigned long s_next_attempt_ms = 0;
unsigned long s_backoff_ms = kUnknownBackoffMs;
bool s_scheduled = false;

/** "-N ft" or "GND", the shape the panel and the tag already expect. */
void formatAlt(float meters, bool on_ground, char* out, size_t out_len) {
  if (on_ground) {
    strncpy(out, "GND", out_len - 1);
    out[out_len - 1] = '\0';
    return;
  }
  snprintf(out, out_len, "%d ft", static_cast<int>(metersToFeet(meters) + 0.5f));
}

/** Header value as a number, -1 when absent (anonymous tier may not send it). */
long headerNumber(HTTPClient& http, const char* name) {
  const String value = http.header(name);
  if (value.length() == 0) {
    return -1;
  }
  return value.toInt();
}

}  // namespace

bool dueNow(unsigned long now_ms) {
  if (!s_scheduled) {
    return true;
  }
  return static_cast<long>(now_ms - s_next_attempt_ms) >= 0;
}

void noteAttempt(unsigned long now_ms) {
  s_scheduled = true;
  s_next_attempt_ms = now_ms + s_backoff_ms;
}

unsigned long nextAttemptMs(long now_epoch) {
  const int interval_s = s_budget.intervalSeconds(now_epoch);
  const unsigned long ms = static_cast<unsigned long>(interval_s) * 1000UL;
  s_backoff_ms = ms < kMinBackoffMs ? kMinBackoffMs : ms;
  return s_backoff_ms;
}

void resetBudget() {
  s_budget = CreditBudget();
  s_next_attempt_ms = 0;
  s_backoff_ms = kUnknownBackoffMs;
  s_scheduled = false;
}

bool lookupFix(const char* hex, Fix* out) {
  if (out == nullptr) {
    return false;
  }
  *out = Fix{};
  if (hex == nullptr || hex[0] == '\0') {
    return false;  // a serial query with no address can only be invalid
  }
  out->attempted = true;

  String url = kOsApiBase;
  url += hex;
  url += "&extended=1";

  // The query answers with exactly one aircraft, so there is nothing to filter out beyond
  // the envelope: a serial-only request is ~200 B.
  JsonDocument filter;
  filter["time"] = true;
  filter["states"] = true;

  // Function-local session on purpose: its teardown below returns the record buffers to
  // the feed poll that comes next.
  WiFiClientSecure client;
  HTTPClient http;
  JsonDocument doc;
  int http_code = 0;
  const bool answered = services::adsb::getJsonDocument(
      client, http, url, "osky", doc, filter, /*keep_alive=*/false,
      /*out_socket_reused=*/nullptr, /*header_name=*/nullptr, /*header_value=*/nullptr,
      &http_code);
  services::clock::setFromHttpDate(http.header("Date").c_str(), millis());

  const long remaining = headerNumber(http, "X-Rate-Limit-Remaining");
  if (remaining >= 0) {
    s_budget.noteRemaining(remaining);
    nextAttemptMs(services::clock::nowEpoch(millis()));
  }
  if (http_code == 429) {
    const long retry_s = headerNumber(http, "X-Rate-Limit-Retry-After-Seconds");
    out->rate_limited = true;
    out->retry_after_s = retry_s > 0 ? static_cast<int>(retry_s) : 60;
    s_backoff_ms = static_cast<unsigned long>(out->retry_after_s) * 1000UL;
    Serial.printf("osky: rate limited, waiting %d s\n", out->retry_after_s);
  }
  http.end();
  client.stop();

  if (!answered) {
    return false;
  }
  JsonArray states = doc["states"].as<JsonArray>();
  if (states.isNull() || states.size() == 0) {
    Serial.printf("osky: %s not in the network\n", hex);
    return false;
  }
  JsonArray row = states[0];
  if (!row[6].is<float>() || !row[5].is<float>()) {
    Serial.printf("osky: %s has no position\n", hex);
    return false;
  }
  // The callsign is the one thing that makes a hex target readable on the panel.
  if (row[1].is<const char*>()) {
    const char* cs = row[1].as<const char*>();
    size_t w = 0;
    for (const char* p = cs; *p != '\0' && *p != ' ' && w + 1 < sizeof(out->callsign); ++p) {
      out->callsign[w++] = *p;
    }
    out->callsign[w] = '\0';
  }
  const long response_time = doc["time"] | 0L;
  const long time_position = row[3].is<long>() ? row[3].as<long>() : 0L;
  out->lat = row[6].as<float>();
  out->lon = row[5].as<float>();
  out->on_ground = row[8].is<bool>() ? row[8].as<bool>() : false;
  const float velocity = row[9].is<float>() ? row[9].as<float>() : 0.0f;
  out->gs_knots = msToKnots(velocity);
  out->track_valid = row[10].is<float>();
  out->track_deg = out->track_valid ? row[10].as<float>() : 0.0f;
  const float alt_m = row[7].is<float>() ? row[7].as<float>()
                                         : (row[13].is<float>() ? row[13].as<float>() : 0.0f);
  formatAlt(alt_m, out->on_ground, out->alt, sizeof(out->alt));
  out->pos_age_ms =
      static_cast<uint32_t>(positionAgeSeconds(response_time, time_position) * 1000.0f);
  out->found = true;

  Serial.printf("osky: fallback %s ok (%s), %.4f/%.4f %s %.0f kt, %ld credits left\n", hex,
                out->callsign[0] != '\0' ? out->callsign : "-", out->lat, out->lon,
                out->alt, out->gs_knots, remaining);
  return true;
}

}  // namespace services::open_sky
