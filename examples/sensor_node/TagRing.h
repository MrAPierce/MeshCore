#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace sensor_node {

// 2024-05-15 20:50 UTC, the same floor the clkreboot command uses.
constexpr uint32_t CLOCK_FLOOR_UNIX = 1715770351UL;

// Set B advert content: 2-byte salt, 2-byte counter, 4-byte encrypted CustID, 3-byte tag.
constexpr size_t TAG_CONTENT_BYTES = 11;
// Stored record: u32 Unix time (little-endian), then the content.
constexpr size_t TAG_RECORD_BYTES = 4 + TAG_CONTENT_BYTES;
// 4 + 10 * 15 = 154 for the page, plus the 4-byte timestamp header = 158 <= 167 encrypted.
constexpr uint8_t TAG_PAGE_RECORDS = 10;
constexpr size_t PAGE_HEADER = 4;
// Logical cursors travel as u16 on the wire, so the ring holds at most this many records.
constexpr uint32_t TAG_RING_MAX_SLOTS = 65535;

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

// Ring state, stored in the index file. Records sit in slots head-count .. head-1 (mod capacity),
// oldest first. When the ring is full the next record overwrites the oldest one at head.
struct TagRingIndex {
  uint32_t capacity = 0;
  uint32_t head = 0;
  uint32_t count = 0;
  uint32_t overwritten = 0;

  static constexpr size_t BYTES = 4 + 4 * 4;  // "TRI1", capacity, head, count, overwritten

  // Returns bytes written, or 0 if out is too small.
  size_t serialize(uint8_t* out, size_t outLen) const {
    if (outLen < BYTES) return 0;
    memcpy(out, "TRI1", 4);
    wire::put32(out + 4, capacity);
    wire::put32(out + 8, head);
    wire::put32(out + 12, count);
    wire::put32(out + 16, overwritten);
    return BYTES;
  }

  // Replaces the index only if the whole image is valid.
  bool deserialize(const uint8_t* in, size_t inLen) {
    if (inLen != BYTES || memcmp(in, "TRI1", 4) != 0) return false;
    TagRingIndex t;
    t.capacity = wire::get32(in + 4);
    t.head = wire::get32(in + 8);
    t.count = wire::get32(in + 12);
    t.overwritten = wire::get32(in + 16);
    if (t.capacity == 0 || t.capacity > TAG_RING_MAX_SLOTS || t.head >= t.capacity || t.count > t.capacity) return false;
    *this = t;
    return true;
  }
};

// First UTC hour the RAM hourly series needs at boot. With no records it starts at the current hour.
// Otherwise it starts at the oldest held hour, but no further back than slots hours.
inline uint32_t hourlySeriesStart(uint32_t currentHour, bool hasRecords, uint32_t oldestHour, uint32_t slots) {
  if (!hasRecords) return currentHour;
  uint32_t floorHour = currentHour >= slots ? currentHour - slots + 1 : 0;
  return oldestHour > floorHour ? oldestHour : floorHour;
}

// Slots that fit in freeBytes once reserveBytes are kept free for the other stores.
inline uint32_t ringSlotsForFreeBytes(uint32_t freeBytes, uint32_t reserveBytes) {
  if (freeBytes <= reserveBytes) return 0;
  uint32_t slots = (freeBytes - reserveBytes) / TAG_RECORD_BYTES;
  return slots > TAG_RING_MAX_SLOTS ? TAG_RING_MAX_SLOTS : slots;
}

// Io provides bool readSlot(uint32_t slot, uint8_t* out) and bool writeSlot(uint32_t slot, const uint8_t* in),
// each moving exactly TAG_RECORD_BYTES.
template <typename Io>
class TagRing {
public:
  explicit TagRing(Io& io) : _io(io) {}

  const TagRingIndex& index() const { return _idx; }
  void setIndex(const TagRingIndex& idx) { _idx = idx; }

  // Returns false if the clock is not trusted, the ring has no slots, or the slot write failed.
  bool recordAdvert(uint32_t time, const uint8_t content[TAG_CONTENT_BYTES]) {
    if (time < CLOCK_FLOOR_UNIX || _idx.capacity == 0) return false;
    TagRecord r;
    r.time = time;
    memcpy(r.content, content, TAG_CONTENT_BYTES);
    uint8_t buf[TAG_RECORD_BYTES];
    encodeRecord(r, buf);
    if (!_io.writeSlot(_idx.head, buf)) return false;
    if (_idx.count < _idx.capacity) {
      _idx.count++;
    } else {
      _idx.overwritten++;
    }
    _idx.head = (_idx.head + 1) % _idx.capacity;
    return true;
  }

  // Record at logical position k, where 0 is the oldest. Returns false if k is out of range or the read failed.
  bool readRecord(uint32_t k, TagRecord& out) const {
    if (k >= _idx.count) return false;
    uint32_t slot = (_idx.head + _idx.capacity - _idx.count + k) % _idx.capacity;
    uint8_t buf[TAG_RECORD_BYTES];
    if (!_io.readSlot(slot, buf)) return false;
    out = decodeRecord(buf);
    return true;
  }

  bool oldestRecord(TagRecord& out) const { return readRecord(0, out); }
  bool newestRecord(TagRecord& out) const { return _idx.count > 0 && readRecord(_idx.count - 1, out); }

  // Fills one page with records in [startTime, endTime), oldest first. Records are time-ordered
  // (oldest to newest) while the clock moves forward, so the scan starts at the first record
  // at or after startTime. A page can be empty and still say "more". Returns bytes written, or 0 if a slot read failed.
  size_t readPage(uint32_t startTime, uint32_t endTime, uint32_t cursor, uint8_t* out, size_t outLen) const {
    uint32_t lower = 0;
    if (!lowerBound(startTime, lower)) return 0;
    uint32_t i = cursor > lower ? cursor : lower;
    TagRecord page[TAG_PAGE_RECORDS];
    uint8_t got = 0;
    bool ended = false;
    while (i < _idx.count && got < TAG_PAGE_RECORDS) {
      TagRecord r;
      if (!readRecord(i, r)) return 0;
      if (r.time >= endTime) {
        ended = true;
        break;
      }
      i++;
      page[got++] = r;
    }
    return encodePage(page, got, i, !ended && i < _idx.count, out, outLen);
  }

  // Number of records with startTime <= time < endTime. False if a slot read failed.
  bool countRange(uint32_t startTime, uint32_t endTime, uint32_t& n) const {
    uint32_t a = 0, b = 0;
    if (!lowerBound(startTime, a) || !lowerBound(endTime, b)) return false;
    n = b - a;
    return true;
  }

  // First logical position whose time is >= t, or count if none. False if a slot read failed.
  bool lowerBound(uint32_t t, uint32_t& pos) const {
    uint32_t lo = 0, hi = _idx.count;
    while (lo < hi) {
      uint32_t mid = lo + (hi - lo) / 2;
      TagRecord r;
      if (!readRecord(mid, r)) return false;
      if (r.time < t) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    pos = lo;
    return true;
  }

private:
  Io& _io;
  TagRingIndex _idx;
};

}  // namespace sensor_node

