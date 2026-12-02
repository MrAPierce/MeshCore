#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace sensor_node {

// 2024-05-15 20:50 UTC, the same floor the clkreboot command uses.
constexpr uint32_t CLOCK_FLOOR_UNIX = 1715770351UL;

// Set B advert content, in on-air order: 2-byte advert counter (big endian, plain text), 3-byte encrypted
// CustID, 2-byte encrypted temperature, 2-byte salt, 2-byte tag. The final plaintext byte of the CustID
// is the group number. The node cannot decrypt, so it stores these bytes as they were received. The
// 11 bytes fill the 16-byte flash slot.
constexpr size_t TAG_CONTENT_BYTES = 11;
// Stored record: u32 Unix time (little-endian), then the content.
constexpr size_t TAG_RECORD_BYTES = 4 + TAG_CONTENT_BYTES;
// 4 + 10 * 15 = 154 for the page, plus the 4-byte timestamp header = 158 <= 167 encrypted.
constexpr uint8_t TAG_PAGE_RECORDS = 10;
constexpr size_t PAGE_HEADER = 4;
// Logical cursors travel as u16 on the wire, so the log holds at most this many records.
constexpr uint32_t TAG_LOG_MAX_RECORDS = 65535;

struct TagRecord {
  uint32_t time;
  uint8_t content[TAG_CONTENT_BYTES];
};

namespace wire {
inline void put16(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
inline void put32(uint8_t* p, uint32_t v) {
  put16(p, v);
  put16(p + 2, v >> 16);
}
inline uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t get32(const uint8_t* p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }
}  // namespace wire

inline void encodeRecord(const TagRecord& r, uint8_t* out) {
  wire::put32(out, r.time);
  memcpy(out + 4, r.content, TAG_CONTENT_BYTES);
}

inline TagRecord decodeRecord(const uint8_t* in) {
  TagRecord r;
  r.time = wire::get32(in);
  memcpy(r.content, in + 4, TAG_CONTENT_BYTES);
  return r;
}

// Wire page body: u16 nextCursor, u8 flags (bit 0 = more), u8 count, then count x 15-byte records.
// Returns bytes written, or 0 if out is too small.
inline size_t encodePage(const TagRecord* page, uint8_t got, uint32_t nextCursor, bool more, uint8_t* out, size_t outLen) {
  size_t need = PAGE_HEADER + (size_t)got * TAG_RECORD_BYTES;
  if (outLen < need) return 0;
  wire::put16(out, nextCursor);
  out[2] = more ? 1 : 0;
  out[3] = got;
  for (uint8_t i = 0; i < got; i++) {
    encodeRecord(page[i], out + PAGE_HEADER + i * TAG_RECORD_BYTES);
  }
  return need;
}

// First UTC hour the RAM hourly series needs at boot. With no records it starts at the current hour.
// Otherwise it starts at the oldest held hour, but no further back than slots hours.
inline uint32_t hourlySeriesStart(uint32_t currentHour, bool hasRecords, uint32_t oldestHour, uint32_t slots) {
  if (!hasRecords) return currentHour;
  uint32_t floorHour = currentHour >= slots ? currentHour - slots + 1 : 0;
  return oldestHour > floorHour ? oldestHour : floorHour;
}

}  // namespace sensor_node

