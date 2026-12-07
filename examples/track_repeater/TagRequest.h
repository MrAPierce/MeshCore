#pragma once

#include <stddef.h>
#include <stdint.h>
#include "TagRecord.h"
#include "BleSettings.h"

namespace track_repeater {

// Request type a gateway sends to page through stored tag records. MeshCore's own requests use
// 0x00-0x09, so this is kept well above them.
constexpr uint8_t REQ_TYPE_GET_TAG_PAGE = 0x80;

// Request type that sets the daily scan window: i8 tz, u8 startHour, u8 endHour (local hours, end
// exclusive). The server works the window out from the sensor's location, which the sensor never holds.
constexpr uint8_t REQ_TYPE_SET_SCAN_WINDOW = 0x81;
constexpr size_t SCAN_WINDOW_REQUEST_LEN = 1 + 3;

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
};

// True and fills out if payload is a scan window request. Trailing cipher padding is ignored.
inline bool parseScanWindowRequest(const uint8_t* payload, size_t len, ScanWindowRequest& out) {
  if (payload == nullptr || len < SCAN_WINDOW_REQUEST_LEN || payload[0] != REQ_TYPE_SET_SCAN_WINDOW) return false;
  out.tz = (int8_t)payload[1];
  out.startHour = payload[2];
  out.endHour = payload[3];
  return true;
}

// Applies the window to the settings. Returns false, leaving them unchanged, if it is not valid.
// changed says whether anything differed, so the caller only saves when it must. Whether scanning is
// switched on or off is the owner's choice and is never touched.
inline bool applyScanWindow(BleSettings& s, const ScanWindowRequest& req, bool& changed) {
  BleSettings next = s;
  next.tzHours = req.tz;
  next.startHour = req.startHour;
  next.endHour = req.endHour;
  if (validateBleSettings(next) != NULL) return false;
  changed = next.tzHours != s.tzHours || next.startHour != s.startHour || next.endHour != s.endHour;
  s = next;
  return true;
}

}  // namespace track_repeater
