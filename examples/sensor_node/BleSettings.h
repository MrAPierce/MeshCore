#pragma once

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

namespace sensor_node {

struct BleSettings {
  bool enabled;
  uint8_t startHour;   // local hour, inclusive
  uint8_t endHour;     // local hour, exclusive; no midnight wrap
  int8_t tzHours;      // local offset from UTC
  uint16_t intervalMs; // scan interval
  uint16_t durationMs; // scan window within each interval

  BleSettings()
      : enabled(true), startHour(6), endHour(20), tzHours(0),
        intervalMs(100), durationMs(50) {}
};

// Returns NULL when valid, otherwise a short reason.
inline const char* validateBleSettings(const BleSettings& s) {
  if (s.endHour > 24) return "end hour must be 0-24";
  if (s.startHour >= s.endHour) return "start must be before end";
  if (s.tzHours < -12 || s.tzHours > 14) return "tz must be -12 to 14";
  if (s.intervalMs < 3 || s.intervalMs > 10240) return "interval must be 3-10240 ms";
  if (s.durationMs < 3 || s.durationMs > s.intervalMs) return "duration must be 3 ms to interval";
  return NULL;
}

// True when the UTC unix time falls in the configured local daylight window.
inline bool inScanWindow(const BleSettings& s, uint32_t unixTime) {
  if (!s.enabled) return false;
  int32_t local = (int32_t)(unixTime / 3600) + s.tzHours;
  int32_t hour = ((local % 24) + 24) % 24;
  return hour >= s.startHour && hour < s.endHour;
}

// Parses one integer token in [lo, hi]. Returns false on any other input.
inline bool parseBleInt(const char* text, long lo, long hi, long& out) {
  char* end = NULL;
  long v = strtol(text, &end, 10);
  if (end == text || *end != '\0') return false;
  if (v < lo || v > hi) return false;
  out = v;
  return true;
}

// Handles "ble <sub> [args]" with the prefix already stripped.
// Writes a one-line reply. Returns false when the command is not recognised.
inline bool applyBleCommand(BleSettings& s, const char* args, char* reply, size_t replyLen) {
  char sub[16] = {0};
  const char* rest = args;
  size_t n = 0;
  while (rest[n] && rest[n] != ' ' && n < sizeof(sub) - 1) {
    sub[n] = rest[n];
    n++;
  }
  sub[n] = '\0';
  rest += n;
  while (*rest == ' ') rest++;

  BleSettings next = s;
  long v = 0;
  if (strcmp(sub, "on") == 0) {
    next.enabled = true;
  } else if (strcmp(sub, "off") == 0) {
    next.enabled = false;
  } else if (strcmp(sub, "hours") == 0) {
    char a[8] = {0}, b[8] = {0};
    if (sscanf(rest, "%7s %7s", a, b) != 2 || !parseBleInt(a, 0, 24, v)) {
      snprintf(reply, replyLen, "ERR usage: ble hours <start> <end>");
      return true;
    }
    next.startHour = (uint8_t)v;
    if (!parseBleInt(b, 0, 24, v)) {
      snprintf(reply, replyLen, "ERR usage: ble hours <start> <end>");
      return true;
    }
    next.endHour = (uint8_t)v;
  } else if (strcmp(sub, "tz") == 0) {
    if (!parseBleInt(rest, -12, 14, v)) {
      snprintf(reply, replyLen, "ERR usage: ble tz <-12..14>");
      return true;
    }
    next.tzHours = (int8_t)v;
  } else if (strcmp(sub, "interval") == 0) {
    if (!parseBleInt(rest, 3, 10240, v)) {
      snprintf(reply, replyLen, "ERR usage: ble interval <3..10240 ms>");
      return true;
    }
    next.intervalMs = (uint16_t)v;
  } else if (strcmp(sub, "duration") == 0) {
    if (!parseBleInt(rest, 3, 10240, v)) {
      snprintf(reply, replyLen, "ERR usage: ble duration <3..10240 ms>");
      return true;
    }
    next.durationMs = (uint16_t)v;
  } else if (strcmp(sub, "status") == 0) {
    snprintf(reply, replyLen, "ble %s hours %u-%u tz %d interval %u duration %u",
             s.enabled ? "on" : "off", s.startHour, s.endHour, s.tzHours,
             s.intervalMs, s.durationMs);
    return true;
  } else {
    return false;
  }

  const char* err = validateBleSettings(next);
  if (err) {
    snprintf(reply, replyLen, "ERR %s", err);
    return true;
  }
  s = next;
  snprintf(reply, replyLen, "OK");
  return true;
}

}  // namespace sensor_node
