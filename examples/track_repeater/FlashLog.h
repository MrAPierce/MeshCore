// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

#include "TagRecord.h"

namespace track_repeater {

// The log lives in whole erase pages of raw flash. Page layout, little-endian:
//   16-byte header: "TGL1", u32 sequence, u32 ~sequence, u32 0
//   255 slots of 16 bytes: u32 time, the content, then a crc8 of those 15 bytes
// A slot is written once, in one program call, and never changed. Sequence numbers rise by one per
// page, so after a reset the newest page and the pages before it come from the headers alone.
// When every page is in use the next record erases the oldest page, which drops its 255 records.
constexpr uint32_t LOG_PAGE_BYTES = 4096;
constexpr uint32_t LOG_SLOT_BYTES = 16;
constexpr uint32_t LOG_SLOTS_PER_PAGE = LOG_PAGE_BYTES / LOG_SLOT_BYTES - 1;
constexpr uint32_t LOG_MAX_PAGES = TAG_LOG_MAX_RECORDS / LOG_SLOTS_PER_PAGE;
static_assert(TAG_RECORD_BYTES + 1 <= LOG_SLOT_BYTES, "record plus check byte must fit in a slot");

inline uint8_t logCrc8(const uint8_t* p, size_t n) {
  uint8_t crc = 0;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  }
  return crc;
}

inline bool logAllErased(const uint8_t* p, size_t n) {
  for (size_t i = 0; i < n; i++) {
    if (p[i] != 0xFF) return false;
  }
  return true;
}

// Flash provides, with page numbers counted from the start of the log region:
//   uint32_t pageCount() const
//   bool read(uint32_t page, uint32_t offset, uint8_t* out, uint32_t len) const
//   bool program(uint32_t page, uint32_t offset, const uint8_t* in, uint32_t len)  // 4-byte aligned, erased bytes only
//   bool erase(uint32_t page)
template <typename Flash>
class FlashLog {
public:
  explicit FlashLog(Flash& flash) : _f(flash) {}

  // Finds the newest page and the next free slot. False if the region is too small or unreadable.
  bool begin() {
    _ready = false;
    _used = 0;
    _head = 0;
    _headSeq = 0;
    _headSlots = 0;
    _pages = _f.pageCount();
    if (_pages > LOG_MAX_PAGES) _pages = LOG_MAX_PAGES;
    if (_pages < 2) return false;

    bool any = false;
    for (uint32_t p = 0; p < _pages; p++) {
      uint32_t seq;
      if (readHeader(p, seq) && (!any || seq > _headSeq)) {
        any = true;
        _head = p;
        _headSeq = seq;
      }
    }
    if (any) {
      _used = 1;
      // Older pages sit in the pages just before the head, with sequence numbers counting down.
      while (_used < _pages && _headSeq > _used) {
        uint32_t seq;
        uint32_t back = (_head + _pages - _used) % _pages;
        if (!readHeader(back, seq) || seq != _headSeq - _used) break;
        _used++;
      }
      if (!firstEmptySlot(_head, _headSlots)) {
        _used = 0;
        return false;
      }
    }
    _ready = true;
    return true;
  }

  bool ready() const { return _ready; }
  uint32_t pages() const { return _pages; }
  uint32_t pagesInUse() const { return _used; }
  uint32_t capacity() const { return _pages * LOG_SLOTS_PER_PAGE; }
  // Slots in use, including any damaged ones.
  uint32_t count() const { return _used == 0 ? 0 : (_used - 1) * LOG_SLOTS_PER_PAGE + _headSlots; }
  uint32_t pagesErased() const { return _erases; }    // erases since boot
  uint32_t pagesEvicted() const { return _evicted; }  // oldest pages dropped since boot
  uint32_t writeFailures() const { return _writeFailures; }

  // Returns false if the clock is not trusted, the log is not ready, or flash failed.
  bool recordAdvert(uint32_t time, const uint8_t content[TAG_CONTENT_BYTES]) {
    if (!_ready || time < CLOCK_FLOOR_UNIX) return false;
    if (_used == 0 || _headSlots >= LOG_SLOTS_PER_PAGE) {
      if (!openNextPage()) {
        _writeFailures++;
        return false;
      }
    }
    TagRecord r;
    r.time = time;
    memcpy(r.content, content, TAG_CONTENT_BYTES);
    uint8_t slot[LOG_SLOT_BYTES];
    encodeRecord(r, slot);
    slot[LOG_SLOT_BYTES - 1] = logCrc8(slot, TAG_RECORD_BYTES);
    uint32_t offset = LOG_SLOT_BYTES * (1 + _headSlots);
    _headSlots++;  // moves on even if the write fails, so a half-written slot is never reused
    if (!_f.program(_head, offset, slot, LOG_SLOT_BYTES)) {
      _writeFailures++;
      return false;
    }
    return true;
  }

  // Record at logical position k, where 0 is the oldest. False if k is out of range, unreadable or damaged.
  bool readRecord(uint32_t k, TagRecord& out) const { return readSlot(k, out) == SLOT_OK; }

  // Oldest and newest readable records. A damaged slot is skipped, but only a page's worth are tried.
  bool oldestRecord(TagRecord& out) const {
    uint32_t total = count();
    for (uint32_t k = 0; k < total && k < LOG_SLOTS_PER_PAGE; k++) {
      SlotRead s = readSlot(k, out);
      if (s == SLOT_OK) return true;
      if (s != SLOT_BAD) return false;
    }
    return false;
  }
  bool newestRecord(TagRecord& out) const {
    uint32_t total = count();
    for (uint32_t i = 0; i < total && i < LOG_SLOTS_PER_PAGE; i++) {
      SlotRead s = readSlot(total - 1 - i, out);
      if (s == SLOT_OK) return true;
      if (s != SLOT_BAD) return false;
    }
    return false;
  }

  // Fills one page with records in [startTime, endTime), oldest first. Records are time-ordered
  // while the clock moves forward, so the scan starts at the first record at or after startTime.
  // The cursor counts slots from the oldest one, so it shifts when an old page is dropped.
  // A page can be empty and still say "more". Returns bytes written, or 0 if flash could not be read.
  size_t readPage(uint32_t startTime, uint32_t endTime, uint32_t cursor, uint8_t* out, size_t outLen) const {
    uint32_t lower = 0;
    if (!lowerBound(startTime, lower)) return 0;
    uint32_t i = cursor > lower ? cursor : lower;
    const uint32_t total = count();
    TagRecord page[TAG_PAGE_RECORDS];
    uint8_t got = 0;
    bool ended = false;
    while (i < total && got < TAG_PAGE_RECORDS) {
      TagRecord r;
      SlotRead s = readSlot(i, r);
      if (s == SLOT_IO) return 0;
      if (s == SLOT_BAD) {
        i++;
        continue;
      }
      if (r.time >= endTime) {
        ended = true;
        break;
      }
      i++;
      page[got++] = r;
    }
    return encodePage(page, got, i, !ended && i < total, out, outLen);
  }

  // Number of slots with startTime <= time < endTime. False if flash could not be read.
  bool countRange(uint32_t startTime, uint32_t endTime, uint32_t& n) const {
    uint32_t a = 0, b = 0;
    if (!lowerBound(startTime, a) || !lowerBound(endTime, b)) return false;
    n = b - a;
    return true;
  }

  // First logical position whose time is >= t, or count if none. A damaged slot is passed over
  // to the next readable one. False if flash could not be read.
  bool lowerBound(uint32_t t, uint32_t& pos) const {
    uint32_t lo = 0, hi = count();
    while (lo < hi) {
      uint32_t mid = lo + (hi - lo) / 2;
      uint32_t j = mid;
      TagRecord r;
      SlotRead s;
      for (;;) {
        s = readSlot(j, r);
        if (s != SLOT_BAD || ++j >= hi) break;
      }
      if (s == SLOT_IO) return false;
      if (s != SLOT_OK) {  // nothing readable in [mid, hi)
        hi = mid;
      } else if (r.time < t) {
        lo = j + 1;
      } else {
        hi = mid;
      }
    }
    pos = lo;
    return true;
  }

  // Erases every page that holds data and starts an empty log.
  bool eraseAll() {
    if (_pages < 2) return false;
    _ready = false;
    _used = 0;
    _headSlots = 0;
    for (uint32_t p = 0; p < _pages; p++) {
      bool blank = false;
      if (!isBlank(p, blank)) return false;
      if (!blank) {
        if (!_f.erase(p)) return false;
        _erases++;
      }
    }
    _ready = true;
    return true;
  }

private:
  enum SlotRead { SLOT_OK, SLOT_BAD, SLOT_RANGE, SLOT_IO };

  bool readHeader(uint32_t page, uint32_t& seq) const {
    uint8_t h[LOG_SLOT_BYTES];
    if (!_f.read(page, 0, h, sizeof(h))) return false;
    if (memcmp(h, "TGL1", 4) != 0) return false;
    uint32_t s = wire::get32(h + 4);
    if ((uint32_t)~s != wire::get32(h + 8)) return false;
    seq = s;
    return true;
  }

  // Slots fill from the start of a page, so the first erased slot is the next one to write.
  bool firstEmptySlot(uint32_t page, uint32_t& slots) const {
    for (uint32_t s = 0; s < LOG_SLOTS_PER_PAGE; s++) {
      uint8_t buf[LOG_SLOT_BYTES];
      if (!_f.read(page, LOG_SLOT_BYTES * (1 + s), buf, sizeof(buf))) return false;
      if (logAllErased(buf, sizeof(buf))) {
        slots = s;
        return true;
      }
    }
    slots = LOG_SLOTS_PER_PAGE;
    return true;
  }

  bool isBlank(uint32_t page, bool& blank) const {
    uint8_t buf[64];
    for (uint32_t off = 0; off < LOG_PAGE_BYTES; off += sizeof(buf)) {
      if (!_f.read(page, off, buf, sizeof(buf))) return false;
      if (!logAllErased(buf, sizeof(buf))) {
        blank = false;
        return true;
      }
    }
    blank = true;
    return true;
  }

  // Starts the page after the head, erasing it first unless it is already blank. When every page is in
  // use that page holds the oldest records, so it is dropped from the count before the erase.
  bool openNextPage() {
    uint32_t next = _used == 0 ? 0 : (_head + 1) % _pages;
    uint32_t seq = _used == 0 ? 1 : _headSeq + 1;
    if (_used == _pages) {
      _used--;
      _evicted++;
    }
    bool blank = false;
    if (!isBlank(next, blank)) return false;
    if (!blank) {
      if (!_f.erase(next)) return false;
      _erases++;
    }
    uint8_t h[LOG_SLOT_BYTES];
    memcpy(h, "TGL1", 4);
    wire::put32(h + 4, seq);
    wire::put32(h + 8, ~seq);
    wire::put32(h + 12, 0);
    if (!_f.program(next, 0, h, sizeof(h))) return false;
    _head = next;
    _headSeq = seq;
    _used++;
    _headSlots = 0;
    return true;
  }

  SlotRead readSlot(uint32_t k, TagRecord& out) const {
    if (k >= count()) return SLOT_RANGE;
    uint32_t page = (_head + _pages - (_used - 1) + k / LOG_SLOTS_PER_PAGE) % _pages;
    uint8_t buf[LOG_SLOT_BYTES];
    if (!_f.read(page, LOG_SLOT_BYTES * (1 + k % LOG_SLOTS_PER_PAGE), buf, sizeof(buf))) return SLOT_IO;
    if (buf[LOG_SLOT_BYTES - 1] != logCrc8(buf, TAG_RECORD_BYTES) || wire::get32(buf) == 0xFFFFFFFFu) return SLOT_BAD;
    out = decodeRecord(buf);
    return SLOT_OK;
  }

  Flash& _f;
  bool _ready = false;
  uint32_t _pages = 0;      // pages in the region, capped at LOG_MAX_PAGES
  uint32_t _used = 0;       // pages holding data, the head page included
  uint32_t _head = 0;       // page being filled
  uint32_t _headSeq = 0;
  uint32_t _headSlots = 0;  // slots used in the head page
  uint32_t _erases = 0;
  uint32_t _evicted = 0;
  uint32_t _writeFailures = 0;
};

}  // namespace track_repeater
