#pragma once

#include "DayStore.h"

namespace sensor_node {

constexpr uint32_t SECS_PER_DAY = 86400;
constexpr unsigned long TAG_SAVE_INTERVAL_MS = 10UL * 60UL * 1000UL;
static const char* DAY_INDEX_FILE = "/tg_index.bin";

inline void dayPath(uint32_t day, char* path, size_t len) {
  snprintf(path, len, "/tg_%lu.bin", (unsigned long)day);
}

inline bool readNodeFile(FILESYSTEM* fs, const char* path, uint8_t* buf, size_t cap, size_t& len) {
  if (!fs->exists(path)) return false;
#if defined(RP2040_PLATFORM)
  File file = fs->open(path, "r");
#else
  File file = fs->open(path);
#endif
  if (!file) return false;
  len = file.size();
  bool ok = len <= cap && file.read(buf, len) == len;
  file.close();
  return ok;
}

inline bool writeNodeFile(FILESYSTEM* fs, const char* path, const uint8_t* buf, size_t len) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  fs->remove(path);
  File file = fs->open(path, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  File file = fs->open(path, "w");
#else
  File file = fs->open(path, "w", true);
#endif
  if (!file) return false;
  bool ok = file.write(buf, len) == len;
  file.close();
  return ok;
}

// Flash-backed retention: one file per UTC day, listed in DAY_INDEX_FILE. The current day is
// the RAM working set. It is saved at most once per TAG_SAVE_INTERVAL_MS while dirty, so a
// reset loses at most that window.
class DayStorage {
public:
  static constexpr size_t IMAGE_BYTES = TagLog<DAY_CAP>::MAX_IMAGE_BYTES;

  void begin(FILESYSTEM* fs) { this->fs = fs; }

  void load() {
    size_t len = 0;
    if (readNodeFile(fs, DAY_INDEX_FILE, image, sizeof(image), len)) {
      if (!day_index.deserialize(image, len)) {
        Serial.println("day index file invalid, starting empty");
      }
    }
  }

  // Keeps the current day in step with the trusted clock. A new day flushes the old day, adds
  // the new one to the index, and drops the oldest day once RETAINED_DAYS are held. A reboot
  // mid-day reloads the current day from its file.
  void syncDay(uint32_t now) {
    if (now < CLOCK_FLOOR_UNIX) return;
    uint32_t day = now / SECS_PER_DAY;
    if (day_started && day <= current_day) return;
    if (day_started && tags_dirty && flushCurrentDay()) tags_dirty = false;

    bool isNew = !day_index.contains(day);
    uint32_t dropped = 0;
    bool didDrop = day_index.addDay(day, dropped);
    current_day = day;
    day_started = true;
    day_log.clear();
    if (isNew) writeDayIndex();
    if (didDrop) removeDay(dropped);
    if (!isNew) loadDayLog(day, day_log);
  }

  // Returns false when the day is not held, for example after the clock moved backwards.
  bool recordAdvert(uint32_t now, const uint8_t mac[6]) {
    if (!day_started || now / SECS_PER_DAY != current_day || !day_index.contains(current_day)) return false;
    bool ok = day_log.recordAdvert(now, mac);
    if (ok) tags_dirty = true;
    return ok;
  }

  // Saves the current day when dirty and the interval has elapsed.
  void persistIfDue(unsigned long nowMs) {
    if (!tags_dirty || nowMs - last_save_ms < TAG_SAVE_INTERVAL_MS) return;
    if (flushCurrentDay()) {
      tags_dirty = false;
      last_save_ms = nowMs;
    }
  }

  // Hourly total across all tags for one UTC hour. Zero when the day is not held.
  uint32_t hourTotal(uint32_t hour) {
    uint32_t day = hour / 24;
    if (day_started && day == current_day) return day_log.hourTotal(hour);
    if (!day_index.contains(day)) return 0;
    return scratchFor(day)->hourTotal(hour);
  }

  size_t writePage(uint32_t startHour, uint32_t endHour, uint16_t cursor, uint8_t* out, size_t outLen) {
    return writeDayPage<DAY_CAP>(day_index.n, [this](uint8_t i) { return logAt(i); },
                                 startHour, endHour, cursor, out, outLen);
  }

  uint8_t dayCount() const { return day_index.n; }
  uint32_t oldestDay() const { return day_index.oldestDay(); }
  uint32_t evictedDays() const { return day_index.evictedDays; }
  uint32_t currentDay() const { return current_day; }
  uint16_t currentCount() const { return day_log.size(); }

private:
  FILESYSTEM* fs = NULL;
  DayIndex day_index;
  TagLog<DAY_CAP> day_log;      // current UTC day
  TagLog<DAY_CAP> scratch_log;  // one past day, loaded on demand
  uint32_t current_day = 0;
  bool day_started = false;
  uint32_t scratch_day = 0;
  bool scratch_valid = false;
  bool tags_dirty = false;
  unsigned long last_save_ms = 0;
  uint8_t image[IMAGE_BYTES];

  // Returns true when there is nothing to save or the save succeeded.
  bool flushCurrentDay() {
    if (!day_started || !day_index.contains(current_day)) return true;
    return writeDay(current_day, day_log);
  }

  bool writeDay(uint32_t day, const TagLog<DAY_CAP>& log) {
    char path[24];
    dayPath(day, path, sizeof(path));
    size_t n = log.serialize(image, sizeof(image));
    return n > 0 && writeNodeFile(fs, path, image, n);
  }

  bool loadDayLog(uint32_t day, TagLog<DAY_CAP>& log) {
    char path[24];
    dayPath(day, path, sizeof(path));
    size_t len = 0;
    if (!readNodeFile(fs, path, image, sizeof(image), len)) {
      log.clear();
      return false;
    }
    if (!log.deserialize(image, len)) {
      Serial.println("day log file invalid, treating as empty");
      log.clear();
      return false;
    }
    return true;
  }

  void writeDayIndex() {
    size_t n = day_index.serialize(image, sizeof(image));
    writeNodeFile(fs, DAY_INDEX_FILE, image, n);
  }

  void removeDay(uint32_t day) {
    char path[24];
    dayPath(day, path, sizeof(path));
    if (fs->exists(path)) fs->remove(path);
    if (scratch_valid && scratch_day == day) scratch_valid = false;
  }

  // Past days are loaded one at a time into scratch_log. Page requests walk the
  // days in order, so each file is read at most once per request.
  TagLog<DAY_CAP>* scratchFor(uint32_t day) {
    if (!scratch_valid || scratch_day != day) {
      loadDayLog(day, scratch_log);
      scratch_day = day;
      scratch_valid = true;
    }
    return &scratch_log;
  }

  TagLog<DAY_CAP>* logAt(uint8_t i) {
    uint32_t day = day_index.days[i];
    if (day_started && day == current_day) return &day_log;
    return scratchFor(day);
  }
};

}  // namespace sensor_node
