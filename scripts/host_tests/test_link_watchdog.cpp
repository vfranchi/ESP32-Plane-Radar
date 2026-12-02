/**
 * Host test for the half-open-link ladder.
 *
 * The failure this guards against cannot be provoked on a bench: it needs an AP
 * that keeps the association while the path stops carrying data, which is why it
 * cost manual resets before anyone understood it. What has to be right is the
 * DECISION -- plain C++ -- and the classification of an HTTP result as "the link
 * died" versus "the server answered".
 */
#include <cstdio>
#include <string>

#include "services/link_watchdog.h"

namespace {

using services::link::Action;
using services::link::Limits;

constexpr Limits kLimits{4, 1};

int g_checks = 0;
int g_failures = 0;

const char* name(Action action) {
  switch (action) {
    case Action::kNone:
      return "kNone";
    case Action::kNudge:
      return "kNudge";
    case Action::kRestart:
      return "kRestart";
  }
  return "?";
}

void expect(Action got, Action want, const std::string& what) {
  ++g_checks;
  if (got == want) {
    std::printf("ok   %s\n", what.c_str());
    return;
  }
  ++g_failures;
  std::printf("FAIL %s: got %s, want %s\n", what.c_str(), name(got), name(want));
}

void expectBool(bool got, bool want, const std::string& what) {
  ++g_checks;
  if (got == want) {
    std::printf("ok   %s\n", what.c_str());
    return;
  }
  ++g_failures;
  std::printf("FAIL %s: got %d, want %d\n", what.c_str(), static_cast<int>(got),
              static_cast<int>(want));
}

Action step(bool up, uint16_t streak, uint8_t nudges) {
  return services::link::linkWatchdogStep(up, streak, nudges, kLimits);
}

}  // namespace

int main() {
  // The link the driver has given up on is the drop path's business, not this one.
  expect(step(false, 0, 0), Action::kNone, "down link: no action here");
  expect(step(false, 9, 0), Action::kNone, "down link with a huge streak: still no action");

  // A half-open link is only suspected once the whole streak has failed.
  expect(step(true, 0, 0), Action::kNone, "connected and healthy: nothing");
  expect(step(true, 3, 0), Action::kNone, "one short of the streak: still patient");
  expect(step(true, 4, 0), Action::kNudge, "full streak under CONNECTED: nudge");

  // One nudge, then the board stops pretending.
  expect(step(true, 4, 1), Action::kRestart, "streak again after a nudge: restart");
  expect(step(true, 4, 2), Action::kRestart, "still dead later: keep asking to restart");
  // The caller resets the counter when a poll succeeds, so a link that recovers
  // and dies again gets another nudge instead of a reboot.
  expect(step(true, 4, 0), Action::kNudge, "recovered then dead again: nudge again");

  // Classification: what counts as evidence about the link.
  expectBool(services::link::isLinkFailureCode(-29312), true, "-29312 (SSL EOF) is a link failure");
  expectBool(services::link::isLinkFailureCode(-11), true, "-11 (read timeout) is a link failure");
  expectBool(services::link::isLinkFailureCode(-1), true, "-1 (connect failed) is a link failure");
  expectBool(services::link::isLinkFailureCode(200), false, "200 is not a link failure");
  expectBool(services::link::isLinkFailureCode(429), false, "429 (rate limit) is not a link failure");
  expectBool(services::link::isLinkFailureCode(500), false, "500 is not a link failure");

  std::printf("\n%d/%d checks passed\n", g_checks - g_failures, g_checks);
  return g_failures == 0 ? 0 : 1;
}
