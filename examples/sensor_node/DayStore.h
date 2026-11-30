#pragma once

#include "TagLog.h"

namespace sensor_node {

// Retention is one flash file per UTC day. The oldest day is dropped once RETAINED_DAYS
// are held. Each day holds at most DAY_CAP (tag, hour) entries in RAM.
constexpr uint8_t RETAINED_DAYS = 14;
constexpr uint16_t DAY_CAP = 512;
constexpr size_t DAY_INDEX_HEADER = 9;  // "TDI1", u8 count, u32 evictedDays

// Ascending list of the UTC days that have a day file.
struct DayIndex {
  uint32_t days[RETAINED_DAYS];
  uint8_t n = 0;
  uint32_t evictedDays = 0;

  static constexpr size_t MAX_IMAGE_BYTES = DAY_INDEX_HEADER + (size_t)RETAINED_DAYS * 4;

  bool contains(uint32_t day) const {
    for (uint8_t i = 0; i < n; i++) {
      if (days[i] == day) return true;
    }
    return false;
  }

  uint32_t oldestDay() const { return n ? days[0] : 0; }

  // Inserts a day in ascending order. Returns true when a day was dropped to stay within
  // RETAINED_DAYS, and writes its number to dropped. That can be the new day itself
  // when it is older than everything retained.
  bool addDay(uint32_t day, uint32_t& dropped) {
    if (contains(day)) return false;
    uint8_t pos = n;
    while (pos > 0 && days[pos - 1] > day) pos--;
    bool drop = n == RETAINED_DAYS;
    if (drop) {
      evictedDays++;
      if (pos == 0) {
        dropped = day;
        return true;
      }
      dropped = days[0];
      for (uint8_t i = 0; i + 1 < pos; i++) days[i] = days[i + 1];
      pos--;
      n--;
    }
    for (uint8_t i = n; i > pos; i--) days[i] = days[i - 1];
    days[pos] = day;
    n++;
    return drop;
  }

  // Returns bytes written, or 0 if out is too small.
  size_t serialize(uint8_t* out, size_t outLen) const {
    size_t need = DAY_INDEX_HEADER + (size_t)n * 4;
    if (outLen < need) return 0;
    memcpy(out, "TDI1", 4);
    out[4] = n;
    put32(out + 5, evictedDays);
    for (uint8_t i = 0; i < n; i++) put32(out + DAY_INDEX_HEADER + i * 4, days[i]);
    return need;
  }

  // Replaces the index only if the whole image is valid and the days are ascending.
  bool deserialize(const uint8_t* in, size_t inLen) {
    if (inLen < DAY_INDEX_HEADER || memcmp(in, "TDI1", 4) != 0) return false;
    uint8_t count = in[4];
    if (count > RETAINED_DAYS || inLen != DAY_INDEX_HEADER + (size_t)count * 4) return false;
    uint32_t tmp[RETAINED_DAYS];
    for (uint8_t i = 0; i < count; i++) {
      tmp[i] = get32(in + DAY_INDEX_HEADER + i * 4);
      if (i > 0 && tmp[i] <= tmp[i - 1]) return false;
    }
    for (uint8_t i = 0; i < count; i++) days[i] = tmp[i];
    n = count;
    evictedDays = get32(in + 5);
    return true;
  }

private:
  static void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
  }
  static uint32_t get32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  }
};

// Serves one page across the retained days, oldest first. The cursor is a global entry
// index, so a page ends at a day boundary. sourceAt(i) returns the log for day i, or nullptr
// when that day has no log. A page can be empty and still say "more"; the server keeps asking
// until the flag is clear.
template <uint16_t CAP, typename Source>
size_t writeDayPage(uint8_t dayCount, Source sourceAt, uint32_t startHour, uint32_t endHour,
                    uint16_t cursor, uint8_t* out, size_t outLen) {
  TagEntry page[TAG_PAGE_RECORDS];
  uint32_t base = 0;
  for (uint8_t i = 0; i < dayCount; i++) {
    const TagLog<CAP>* log = sourceAt(i);
    uint32_t n = log ? log->size() : 0;
    if (cursor < base + n) {
      uint16_t local = cursor - base;
      uint16_t after = local;
      uint8_t got = log->readPage(startHour, endHour, local, page, TAG_PAGE_RECORDS, after);
      bool more = after < n || i + 1 < dayCount;
      return encodePage(page, got, base + after, more, out, outLen);
    }
    base += n;
  }
  return encodePage(page, 0, cursor, false, out, outLen);
}

}  // namespace sensor_node
