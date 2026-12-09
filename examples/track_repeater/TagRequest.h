// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "TagRecord.h"
#include "BleSettings.h"

namespace track_repeater {

// Request type a gateway sends to page through stored tag records. MeshCore's own requests use
// 0x00-0x09, so this is kept well above them.
constexpr uint8_t REQ_TYPE_GET_TAG_PAGE = 0x80;

// Request type the gateway sends once a day to a sensor: i8 tz, u8 startHour, u8 endHour (local hours,
// end exclusive), then u32 Unix time. The server works the window out from the sensor's location, which
// the sensor never holds. Start and end both 0 leave the window as it is, and a time of 0 means none is
// given. The time lets a sensor with no clock chip fix itself after a power cut.
constexpr uint8_t REQ_TYPE_SET_SCAN_WINDOW = 0x81;
constexpr size_t SCAN_WINDOW_REQUEST_LEN = 1 + 3 + 4;
// When the sensor's clock is already trusted, the server may only move it forward by this much, so a
// wrong time can't throw a good clock far off.
constexpr uint32_t CLOCK_MAX_STEP_SECS = 24UL * 3600UL;

// payload as handed to the request hook: the type byte, then u32 startTime, u32 endTime (Unix seconds,
// end exclusive) and u16 cursor, all little-endian.
constexpr size_t TAG_PAGE_REQUEST_LEN = 1 + 4 + 4 + 2;

// Matches PERM_ACL_READ_ONLY in helpers/ClientACL.h. The firmware checks the two agree.
constexpr uint8_t ROLE_READ_ONLY = 1;

struct TagPageRequest {
  uint32_t startTime;
  uint32_t endTime;
  uint16_t cursor;
};

// True and fills out if payload is a tag page request. Trailing cipher padding is ignored.
inline bool parseTagPageRequest(const uint8_t* payload, size_t len, TagPageRequest& out) {
  if (payload == nullptr || len < TAG_PAGE_REQUEST_LEN || payload[0] != REQ_TYPE_GET_TAG_PAGE) return false;
  out.startTime = wire::get32(payload + 1);
  out.endTime = wire::get32(payload + 5);
  out.cursor = wire::get16(payload + 9);
  return true;
}

// role is the client's permissions with the role mask applied (guest 0, read-only 1, read-write 2, admin 3).
inline bool canReadTags(uint8_t role) { return role >= ROLE_READ_ONLY; }

struct ScanWindowRequest {
  int8_t tz;
  uint8_t startHour;
  uint8_t endHour;
  uint32_t unixTime;
};

// True and fills out if payload is a scan window request. Trailing cipher padding is ignored.
inline bool parseScanWindowRequest(const uint8_t* payload, size_t len, ScanWindowRequest& out) {
  if (payload == nullptr || len < SCAN_WINDOW_REQUEST_LEN || payload[0] != REQ_TYPE_SET_SCAN_WINDOW) return false;
  out.tz = (int8_t)payload[1];
  out.startHour = payload[2];
  out.endHour = payload[3];
  out.unixTime = wire::get32(payload + 4);
  return true;
}

// Applies the window to the settings. Returns false, leaving them unchanged, if it is not valid.
// changed says whether anything differed, so the caller only saves when it must. Start and end both 0
// mean no window was sent, which changes nothing. Whether scanning is switched on or off is the owner's
// choice and is never touched.
inline bool applyScanWindow(BleSettings& s, const ScanWindowRequest& req, bool& changed) {
  changed = false;
  if (req.startHour == 0 && req.endHour == 0) return true;
  BleSettings next = s;
  next.tzHours = req.tz;
  next.startHour = req.startHour;
  next.endHour = req.endHour;
  if (validateBleSettings(next) != NULL) return false;
  changed = next.tzHours != s.tzHours || next.startHour != s.startHour || next.endHour != s.endHour;
  s = next;
  return true;
}

// Whether to move the clock from current to proposed. Only forward, and only to a real time. A clock that
// has not been set yet takes any such time. One that has is only corrected by a small step.
inline bool shouldSetClock(uint32_t current, uint32_t proposed) {
  if (!clockTrusted(proposed) || proposed <= current) return false;
  return !clockTrusted(current) || proposed - current <= CLOCK_MAX_STEP_SECS;
}

}  // namespace track_repeater
