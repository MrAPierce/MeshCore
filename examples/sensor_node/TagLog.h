#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace sensor_node {

// 2024-05-15 20:50 UTC, the same floor the clkreboot command uses.
constexpr uint32_t CLOCK_FLOOR_UNIX = 1715770351UL;
constexpr uint8_t TAG_PAGE_RECORDS = 19;   // 4 (timestamp) + 4 (page header) + 19 * 8 = 160 <= 167 encrypted
constexpr size_t PAGE_HEADER = 4;
constexpr size_t PAGE_ENTRY = 8;
constexpr size_t TAG_IMAGE_HEADER = 14;
constexpr size_t TAG_IMAGE_ENTRY = 12;

struct TagEntry {
  uint32_t hour;  // UTC hours since epoch
  uint8_t mac[6];
  uint16_t count;
};

// Wire page body: u16 nextCursor, u8 flags (bit 0 = more), u8 count, then count x (6-byte MAC, u16 count).
// Returns bytes written, or 0 if out is too small.
inline size_t encodePage(const TagEntry* page, uint8_t got, uint32_t nextCursor, bool more, uint8_t* out, size_t outLen) {
  size_t need = PAGE_HEADER + (size_t)got * PAGE_ENTRY;
  if (outLen < need) return 0;
  out[0] = (uint8_t)nextCursor;
  out[1] = (uint8_t)(nextCursor >> 8);
  out[2] = more ? 1 : 0;
  out[3] = got;
  uint8_t* p = out + PAGE_HEADER;
  for (uint8_t i = 0; i < got; i++, p += PAGE_ENTRY) {
    memcpy(p, page[i].mac, 6);
    p[6] = (uint8_t)page[i].count;
    p[7] = (uint8_t)(page[i].count >> 8);
  }
  return need;
}

// Sparse per (UTC hour, tag) counts. Oldest UTC day is evicted first when full.
template <uint16_t CAP>
class TagLog {
public:
  TagLog() : _n(0), _evictedDays(0), _evictedEntries(0) {}

  // Returns false if the clock is not trusted or the log is full of one day.
  bool recordAdvert(uint32_t unixTime, const uint8_t mac[6]) {
    if (unixTime < CLOCK_FLOOR_UNIX) return false;
    uint32_t hour = unixTime / 3600;
    for (uint16_t i = _n; i > 0; i--) {
      TagEntry& e = _e[i - 1];
      if (e.hour == hour && sameMac(e.mac, mac)) {
        if (e.count < 0xFFFF) e.count++;
        return true;
      }
    }
    if (_n == CAP && !evictOldestDay(hour / 24)) return false;
    TagEntry& e = _e[_n++];
    e.hour = hour;
    for (int i = 0; i < 6; i++) e.mac[i] = mac[i];
    e.count = 1;
    return true;
  }

  // Sum of all tag counts for one UTC hour (feeds the built-in series).
  uint32_t hourTotal(uint32_t hour) const {
    uint32_t sum = 0;
    for (uint16_t i = 0; i < _n; i++) {
      if (_e[i].hour == hour) sum += _e[i].count;
    }
    return sum;
  }

  // Fills up to max entries whose hour is in [startHour, endHour).
  // cursor is an index into the log; nextCursor is where to resume.
  uint8_t readPage(uint32_t startHour, uint32_t endHour, uint16_t cursor,
                   TagEntry* out, uint8_t max, uint16_t& nextCursor) const {
    uint8_t got = 0;
    uint16_t i = cursor;
    while (i < _n && got < max) {
      const TagEntry& e = _e[i++];
      if (e.hour >= startHour && e.hour < endHour) out[got++] = e;
    }
    nextCursor = i;
    return got;
  }

  // Wire page body: u16 nextCursor, u8 flags (bit 0 = more), u8 count, then count x (6-byte MAC, u16 count).
  // Returns bytes written, or 0 if out is too small.
  size_t writePage(uint32_t startHour, uint32_t endHour, uint16_t cursor, uint8_t* out, size_t outLen) const {
    TagEntry page[TAG_PAGE_RECORDS];
    uint16_t next = cursor;
    uint8_t got = readPage(startHour, endHour, cursor, page, TAG_PAGE_RECORDS, next);
    return encodePage(page, got, next, hasMore(next), out, outLen);
  }

  bool hasMore(uint16_t cursor) const { return cursor < _n; }
  void clear() {
    _n = 0;
    _evictedDays = 0;
    _evictedEntries = 0;
  }
  uint16_t size() const { return _n; }
  uint16_t capacity() const { return CAP; }
  uint32_t evictedDays() const { return _evictedDays; }
  uint32_t evictedEntries() const { return _evictedEntries; }

  static constexpr size_t MAX_IMAGE_BYTES = TAG_IMAGE_HEADER + (size_t)CAP * TAG_IMAGE_ENTRY;

  // Little-endian image: "TLG1", u16 count, u32 evictedDays, u32 evictedEntries, then entries.
  // Returns bytes written, or 0 if out is too small.
  size_t serialize(uint8_t* out, size_t outLen) const {
    size_t need = TAG_IMAGE_HEADER + (size_t)_n * TAG_IMAGE_ENTRY;
    if (outLen < need) return 0;
    memcpy(out, "TLG1", 4);
    put16(out + 4, _n);
    put32(out + 6, _evictedDays);
    put32(out + 10, _evictedEntries);
    uint8_t* p = out + TAG_IMAGE_HEADER;
    for (uint16_t i = 0; i < _n; i++, p += TAG_IMAGE_ENTRY) {
      put32(p, _e[i].hour);
      memcpy(p + 4, _e[i].mac, 6);
      put16(p + 10, _e[i].count);
    }
    return need;
  }

  // Replaces the log only if the whole image is valid. Returns false otherwise.
  bool deserialize(const uint8_t* in, size_t inLen) {
    if (inLen < TAG_IMAGE_HEADER || memcmp(in, "TLG1", 4) != 0) return false;
    uint16_t n = get16(in + 4);
    if (n > CAP || inLen != TAG_IMAGE_HEADER + (size_t)n * TAG_IMAGE_ENTRY) return false;
    const uint8_t* p = in + TAG_IMAGE_HEADER;
    for (uint16_t i = 0; i < n; i++, p += TAG_IMAGE_ENTRY) {
      _e[i].hour = get32(p);
      memcpy(_e[i].mac, p + 4, 6);
      _e[i].count = get16(p + 10);
    }
    _n = n;
    _evictedDays = get32(in + 6);
    _evictedEntries = get32(in + 10);
    return true;
  }

  // UTC day (hour / 24) of the oldest retained entry, or 0 when empty.
  uint32_t oldestDay() const {
    if (_n == 0) return 0;
    uint32_t d = _e[0].hour / 24;
    for (uint16_t i = 1; i < _n; i++) {
      uint32_t x = _e[i].hour / 24;
      if (x < d) d = x;
    }
    return d;
  }

private:
  TagEntry _e[CAP];
  uint16_t _n;
  uint32_t _evictedDays;
  uint32_t _evictedEntries;

  static bool sameMac(const uint8_t* a, const uint8_t* b) {
    for (int i = 0; i < 6; i++) {
      if (a[i] != b[i]) return false;
    }
    return true;
  }

  static void put16(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
  }
  static void put32(uint8_t* p, uint32_t v) {
    put16(p, v);
    put16(p + 2, v >> 16);
  }
  static uint16_t get16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
  static uint32_t get32(const uint8_t* p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

  // Only days older than the incoming record are dropped, so a full log of one day refuses new records.
  bool evictOldestDay(uint32_t incomingDay) {
    if (_n == 0) return false;
    uint32_t day = oldestDay();
    if (day >= incomingDay) return false;
    uint16_t w = 0;
    for (uint16_t r = 0; r < _n; r++) {
      if (_e[r].hour / 24 == day) {
        _evictedEntries++;
      } else {
        _e[w++] = _e[r];
      }
    }
    if (w == _n) return false;
    _n = w;
    _evictedDays++;
    return true;
  }
};

// First UTC hour to feed into the hourly-total series after boot. It starts at the
// oldest retained hour, at most `slots` hours back, or at the current hour when the
// log is empty (so no zeros are invented for hours before the node held any records).
inline uint32_t hourlySeriesStart(uint32_t currentHour, uint32_t oldestHour, bool hasRecords, uint32_t slots) {
  if (!hasRecords) return currentHour;
  uint32_t window = currentHour > slots ? currentHour - slots : 0;
  uint32_t start = oldestHour > window ? oldestHour : window;
  return start > currentHour ? currentHour : start;
}

}  // namespace sensor_node
