#pragma once

#include <cstdint>

/**
 * Liveness for a link that lies.
 *
 * WiFi.status() can sit at WL_CONNECTED through a half-open link: the driver keeps
 * the association while every TCP/TLS handshake dies (start_ssl_client -1 /
 * -29312, MQTT rc=-2/-4). Nothing in the drop path fires, because from the
 * driver's point of view nothing dropped -- so the radar keeps drawing a stale
 * frame until someone pulls the power. The feed poll is the only network probe
 * the board already pays for, so its socket-layer failures are the evidence.
 *
 * The ladder (see linkWatchdog() in main.cpp): a full streak of failures under a
 * "connected" status earns a non-blocking nudge of the driver; a second full
 * streak with no successful poll in between means the nudge did not cure it, and
 * the board reboots into a clean association (NVS keeps WiFi/location/range).
 *
 * Kept free of Arduino/FreeRTOS so the decision can be tested on the host.
 */
namespace services::link {

enum class Action : uint8_t {
  kNone,    ///< nothing to do
  kNudge,   ///< re-associate without blocking (credentials and radio kept)
  kRestart, ///< the nudge did not cure it: reboot the board
};

struct Limits {
  /** Consecutive socket/TLS failures that count as a dead link. */
  uint16_t fail_streak;
  /** Nudges a link may survive before the only cure left is a restart. */
  uint8_t nudges_before_restart;
};

/**
 * One step of the ladder.
 *
 * @param reported_up      WiFi.status() == WL_CONNECTED (the case this exists for)
 * @param fail_streak      consecutive feed polls that died before any HTTP response
 * @param nudges_since_ok  nudges already spent with no successful poll since
 */
inline Action linkWatchdogStep(bool reported_up, uint16_t fail_streak,
                               uint8_t nudges_since_ok, const Limits& limits) {
  if (!reported_up) {
    return Action::kNone;  // the drop path owns that case
  }
  if (fail_streak < limits.fail_streak) {
    return Action::kNone;
  }
  if (nudges_since_ok >= limits.nudges_before_restart) {
    return Action::kRestart;
  }
  return Action::kNudge;
}

/**
 * Whether an HTTP result is evidence about the LINK rather than about the server.
 * A non-positive code never reached HTTP: the socket or the TLS handshake died.
 * A real status (404, 429, 500) came back over a working link, so it must not
 * escalate -- a rate limit has to be unable to reboot this board.
 */
inline bool isLinkFailureCode(int http_code) { return http_code <= 0; }

}  // namespace services::link
