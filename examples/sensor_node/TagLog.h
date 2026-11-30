#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sensor_node {

// 2024-05-15 20:50 UTC, the same floor the clkreboot command uses.
constexpr uint32_t CLOCK_FLOOR_UNIX = 1715770351UL;
constexpr uint8_t TAG_PAGE_RECORDS = 19;

struct TagEntry {
  uint32_t hour;  // UTC hours since epoch
  uint8_t mac[6];
  uint16_t count;
};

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
    if (_n == CAP && !evictOldestDay()) return false;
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

  bool hasMore(uint16_t cursor) const { return cursor < _n; }
  uint16_t size() const { return _n; }
  uint16_t capacity() const { return CAP; }
  uint32_t evictedDays() const { return _evictedDays; }
  uint32_t evictedEntries() const { return _evictedEntries; }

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

  bool evictOldestDay() {
    if (_n == 0) return false;
    uint32_t day = oldestDay();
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

}  // namespace sensor_node
