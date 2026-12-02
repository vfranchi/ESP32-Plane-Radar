#pragma once

#include <cstdint>

/** True when the next boot should show the setup screen first (after credential reset). */
bool wifiShowsSetupScreenOnBoot();
void wifiResetCredentialsAndReboot();
/** Boot flow: connect with UI, open portal only if saved creds fail. */
bool wifiSetupConnect();
/** Reconnect using saved creds; never opens the captive portal. */
bool wifiReconnect();
/** Keeps the LAN config portal alive; call every loop() iteration. */
void wifiLoop();
/**
 * Print the Wi-Fi state, one line per CHANGE (never per loop). Attaches the
 * driver's disconnect-reason handler on first call. Call every loop().
 */
void wifiStatusLogTick();
/** Driver-reported disconnects since boot (the reason code's count, not a guess). */
uint32_t wifiDrops();
/** Half-open links cured by wifiLinkNudge() since boot. */
uint32_t wifiLinkNudges();
/** millis() of the last status/IP change; 0 before the first tick. */
unsigned long wifiStatusSinceMs();
/** Human name for a wl_status_t, for the link-health heartbeat. */
const char* wifiStatusName(int status);
/**
 * Non-blocking cure for a half-open link (status CONNECTED, no data flowing):
 * drops and re-associates without the 45 s block of wifiReconnect() and without
 * WIFI_OFF, so the driver's own reassociation survives and loop() keeps running.
 */
bool wifiLinkNudge();
bool wifiBootButtonPressed();
/** GPIO + interrupt setup; call once early in setup(). */
void bootButtonInit();
/** Latched short tap (survives blocking HTTP/display work). */
bool bootButtonConsumeTap();
/** Call each loop iteration; triggers WiFi reset on long hold. */
void bootButtonPollLongPress();
