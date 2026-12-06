#pragma once

#include <stddef.h>
#include <stdint.h>
#include "TagRecord.h"

namespace track_repeater {

// Request type a gateway sends to page through stored tag records. MeshCore's own requests use
// 0x00-0x09, so this is kept well above them.
constexpr uint8_t REQ_TYPE_GET_TAG_PAGE = 0x80;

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

}  // namespace track_repeater
