#include "../simple_sensor/SensorMesh.h"
#include "TagLog.h"
#include "DayStore.h"
#include "BleSettings.h"
#include "TagScanner.h"

#ifdef DISPLAY_CLASS
  #include "../simple_sensor/UITask.h"
  static UITask ui_task(display);
#endif

// Flash-backed retention: one file per UTC day (/tg_<day>.bin), listed in DAY_INDEX_FILE.
// The current day is the RAM working set; it is saved at most once per
// TAG_SAVE_INTERVAL_MS while dirty, so a reset loses at most that window.
constexpr unsigned long TAG_SAVE_INTERVAL_MS = 10UL * 60UL * 1000UL;
constexpr uint32_t SECS_PER_DAY = 86400;
static const char* BLE_SETTINGS_FILE = "/ble_settings.bin";
static const char* DAY_INDEX_FILE = "/tg_index.bin";
constexpr uint8_t REQ_TYPE_GET_TAG_PAGE = 0x07;   // SensorMesh uses 0x00-0x06 and 0x08-0x09
constexpr int HOURLY_SERIES_SLOTS = 24 * 14;      // built-in hourly-total series, two weeks
constexpr uint32_t SECS_PER_HOUR = 3600;

static FILESYSTEM* node_fs = NULL;
static uint8_t node_image[sensor_node::TagLog<sensor_node::DAY_CAP>::MAX_IMAGE_BYTES];

static void dayPath(uint32_t day, char* path, size_t len) {
  snprintf(path, len, "/tg_%lu.bin", (unsigned long)day);
}

static bool readNodeFile(const char* path, uint8_t* buf, size_t cap, size_t& len) {
  if (!node_fs->exists(path)) return false;
#if defined(RP2040_PLATFORM)
  File file = node_fs->open(path, "r");
#else
  File file = node_fs->open(path);
#endif
  if (!file) return false;
  len = file.size();
  bool ok = len <= cap && file.read(buf, len) == len;
  file.close();
  return ok;
}

static bool writeNodeFile(const char* path, const uint8_t* buf, size_t len) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  node_fs->remove(path);
  File file = node_fs->open(path, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  File file = node_fs->open(path, "w");
#else
  File file = node_fs->open(path, "w", true);
#endif
  if (!file) return false;
  bool ok = file.write(buf, len) == len;
  file.close();
  return ok;
}

// TimeSeriesData::recordData() gates on the clock, so each hourly sample is stamped
// with its hour start. The live clock would drift past the 3600 s gate.
class HourStampClock : public mesh::RTCClock {
public:
  uint32_t stamp = 0;
  uint32_t getCurrentTime() override { return stamp; }
  void setCurrentTime(uint32_t time) override { stamp = time; }
};

class SensorNodeMesh : public SensorMesh {
public:
  SensorNodeMesh(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
     : SensorMesh(board, radio, ms, rng, rtc, tables), hourly_totals(hourly_data, HOURLY_SERIES_SLOTS, SECS_PER_HOUR)
  {
  }

  // Called by the BLE scanner for each matching advert. Returns false when the advert is
  // outside the daylight window, the clock is not trusted, or the clock has moved to a day
  // that is not held (for example, backwards).
  bool onTagAdvert(const uint8_t mac[6]) {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (!sensor_node::inScanWindow(ble_settings, now)) return false;
    if (!day_started || now / SECS_PER_DAY != current_day || !day_index.contains(current_day)) return false;
    bool ok = day_log.recordAdvert(now, mac);
    if (ok) tags_dirty = true;
    return ok;
  }

  sensor_node::BleSettings& bleSettings() { return ble_settings; }

  // Request payload (little-endian): u32 startHour, u32 endHour, u16 cursor.
  uint8_t handleAppRequest(uint8_t perms, uint8_t req_type, const uint8_t* payload, size_t payload_len, uint8_t* reply) override {
    if (req_type != REQ_TYPE_GET_TAG_PAGE || (perms & PERM_ACL_ROLE_MASK) < PERM_ACL_READ_ONLY || payload_len < 10) return 0;
    uint32_t startHour = payload[0] | (payload[1] << 8) | (payload[2] << 16) | ((uint32_t)payload[3] << 24);
    uint32_t endHour = payload[4] | (payload[5] << 8) | (payload[6] << 16) | ((uint32_t)payload[7] << 24);
    uint16_t cursor = payload[8] | (payload[9] << 8);
    size_t n = sensor_node::writeDayPage<sensor_node::DAY_CAP>(
        day_index.n, [this](uint8_t i) { return dayLogAt(i); },
        startHour, endHour, cursor, reply + 4, MAX_PACKET_PAYLOAD - 4);
    return n == 0 ? 0 : 4 + n;
  }

  void loadNodeState() {
    size_t len = 0;
    if (readNodeFile(BLE_SETTINGS_FILE, node_image, sizeof(node_image), len)) {
      if (!sensor_node::deserializeBleSettings(node_image, len, ble_settings)) {
        Serial.println("ble settings file invalid, using defaults");
      }
    }
    if (readNodeFile(DAY_INDEX_FILE, node_image, sizeof(node_image), len)) {
      if (!day_index.deserialize(node_image, len)) {
        Serial.println("day index file invalid, starting empty");
      }
    }
  }

  void saveBleSettings() {
    size_t n = sensor_node::serializeBleSettings(ble_settings, node_image);
    writeNodeFile(BLE_SETTINGS_FILE, node_image, n);
  }

  // Keeps current_day in step with the trusted clock. A new day flushes the old day, adds the
  // new one to the index, and drops the oldest day once RETAINED_DAYS are held. A reboot
  // mid-day reloads the current day from its file.
  void syncDay() {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (now < sensor_node::CLOCK_FLOOR_UNIX) return;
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

  // Saves the current day when dirty and the interval has elapsed.
  void persistTagsIfDue(unsigned long nowMs) {
    if (!tags_dirty || nowMs - last_tag_save_ms < TAG_SAVE_INTERVAL_MS) return;
    if (flushCurrentDay()) {
      tags_dirty = false;
      last_tag_save_ms = nowMs;
    }
  }

  // Returns true when there is nothing to save or the save succeeded.
  bool flushCurrentDay() {
    if (!day_started || !day_index.contains(current_day)) return true;
    return writeDay(current_day, day_log);
  }

  bool writeDay(uint32_t day, const sensor_node::TagLog<sensor_node::DAY_CAP>& log) {
    char path[24];
    dayPath(day, path, sizeof(path));
    size_t n = log.serialize(node_image, sizeof(node_image));
    return n > 0 && writeNodeFile(path, node_image, n);
  }

  bool loadDayLog(uint32_t day, sensor_node::TagLog<sensor_node::DAY_CAP>& log) {
    char path[24];
    dayPath(day, path, sizeof(path));
    size_t len = 0;
    if (!readNodeFile(path, node_image, sizeof(node_image), len)) {
      log.clear();
      return false;
    }
    if (!log.deserialize(node_image, len)) {
      Serial.println("day log file invalid, treating as empty");
      log.clear();
      return false;
    }
    return true;
  }

  void writeDayIndex() {
    size_t n = day_index.serialize(node_image, sizeof(node_image));
    writeNodeFile(DAY_INDEX_FILE, node_image, n);
  }

  void removeDay(uint32_t day) {
    char path[24];
    dayPath(day, path, sizeof(path));
    if (node_fs->exists(path)) node_fs->remove(path);
    if (scratch_valid && scratch_day == day) scratch_valid = false;
  }

  // Past days are loaded one at a time into scratch_log. Page requests walk the
  // days in order, so each file is read at most once per request.
  sensor_node::TagLog<sensor_node::DAY_CAP>* scratchFor(uint32_t day) {
    if (!scratch_valid || scratch_day != day) {
      loadDayLog(day, scratch_log);
      scratch_day = day;
      scratch_valid = true;
    }
    return &scratch_log;
  }

  sensor_node::TagLog<sensor_node::DAY_CAP>* dayLogAt(uint8_t i) {
    uint32_t day = day_index.days[i];
    if (day_started && day == current_day) return &day_log;
    return scratchFor(day);
  }

  // Hourly total across all tags for one UTC hour. Zero when the day is not held.
  uint32_t hourTotalFor(uint32_t hour) {
    uint32_t day = hour / 24;
    if (day_started && day == current_day) return day_log.hourTotal(hour);
    if (!day_index.contains(day)) return 0;
    return scratchFor(day)->hourTotal(hour);
  }

  // Appends one hourly total for every UTC hour that has finished since the last call.
  // Hours with no tags record 0. The first call after boot rebuilds recent hours from the day files.
  void tickHourlyTotals() {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (now < sensor_node::CLOCK_FLOOR_UNIX) return;
    uint32_t currentHour = now / SECS_PER_HOUR;
    if (!totals_started) {
      next_total_hour = sensor_node::hourlySeriesStart(currentHour, day_index.oldestDay() * 24, day_index.n > 0, HOURLY_SERIES_SLOTS);
      totals_started = true;
    }
    while (next_total_hour < currentHour) {
      stamp_clock.stamp = next_total_hour * SECS_PER_HOUR;
      hourly_totals.recordData(&stamp_clock, (float)hourTotalFor(next_total_hour));
      next_total_hour++;
    }
  }

protected:
  sensor_node::BleSettings ble_settings;
  sensor_node::DayIndex day_index;
  sensor_node::TagLog<sensor_node::DAY_CAP> day_log;      // current UTC day
  sensor_node::TagLog<sensor_node::DAY_CAP> scratch_log;  // one past day, loaded on demand
  uint32_t current_day = 0;
  bool day_started = false;
  uint32_t scratch_day = 0;
  bool scratch_valid = false;
  bool tags_dirty = false;
  unsigned long last_tag_save_ms = 0;
  float hourly_data[HOURLY_SERIES_SLOTS];
  TimeSeriesData hourly_totals;
  HourStampClock stamp_clock;
  bool totals_started = false;
  uint32_t next_total_hour = 0;

  void onSensorDataRead() override { }

  // Hourly total across all tags. Reports 0 for an hour with no tags and NAN when the range has no samples.
  int querySeriesData(uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num) override {
    if (max_num < 1) return 0;
    hourly_totals.calcMinMaxAvg(getRTCClock(), start_secs_ago, end_secs_ago, &dest[0], TELEM_CHANNEL_SELF, LPP_GENERIC_SENSOR);
    return 1;
  }

  bool handleCustomCommand(uint32_t sender_timestamp, char* command, char* reply) override {
    if (strcmp(command, "ble") == 0 || memcmp(command, "ble ", 4) == 0) {
      const char* args = command + 3;
      while (*args == ' ') args++;
      if (*args == 0) {
        strcpy(reply, "ERR usage: ble on|off|hours|tz|interval|duration|status");
        return true;
      }
      bool handled = sensor_node::applyBleCommand(ble_settings, args, reply, 80);
      if (handled && strcmp(reply, "OK") == 0) saveBleSettings();
      return handled;
    }
    if (strcmp(command, "tags") == 0) {
      snprintf(reply, 80, "tags day=%lu n=%u days=%u/%u evicted_days=%lu oldest_day=%lu",
               (unsigned long)current_day, (unsigned)day_log.size(),
               (unsigned)day_index.n, (unsigned)sensor_node::RETAINED_DAYS,
               (unsigned long)day_index.evictedDays, (unsigned long)day_index.oldestDay());
      return true;
    }
    return false;
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;

SensorNodeMesh the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

#if defined(NRF52_PLATFORM)
#include <bluefruit.h>

static bool scanner_on = false;
static uint16_t scanner_interval_ms = 0;
static uint16_t scanner_duration_ms = 0;
static unsigned long next_scan_check_ms = 0;

// Reports are queued from the SoftDevice and delivered in loop() context.
// The library does not resume scanning after a delivered report, so resume here
// unless the scanner was stopped while the report was queued.
static void onScanReport(ble_gap_evt_adv_report_t* report) {
  if (!scanner_on) return;
  if (sensor_node::isTagAdvert(report->data.p_data, report->data.len)) {
    the_mesh.onTagAdvert(report->peer_addr.addr);
  }
  Bluefruit.Scanner.resume();
}

static void scannerBegin() {
  Bluefruit.autoConnLed(false);  // the scanner would otherwise blink the connection LED
  if (!Bluefruit.begin(0, 1)) {
    Serial.println("BLE scanner: SoftDevice init failed");
    return;
  }
  Bluefruit.Scanner.setRxCallback(onScanReport);
}

// Runs once a second: scan only inside the daylight window, and restart when
// the interval or duration changes. Passive scanning is the library default.
static void scannerTick(unsigned long nowMs) {
  if ((long)(nowMs - next_scan_check_ms) < 0) return;
  next_scan_check_ms = nowMs + 1000;

  const sensor_node::BleSettings& s = the_mesh.bleSettings();
  bool want = sensor_node::inScanWindow(s, rtc_clock.getCurrentTime());
  bool changed = s.intervalMs != scanner_interval_ms || s.durationMs != scanner_duration_ms;

  if (scanner_on && (!want || changed)) {
    Bluefruit.Scanner.stop();
    scanner_on = false;
  }
  if (want && !scanner_on) {
    Bluefruit.Scanner.setIntervalMS(s.intervalMs, s.durationMs);
    scanner_interval_ms = s.intervalMs;
    scanner_duration_ms = s.durationMs;
    scanner_on = Bluefruit.Scanner.start(0);
  }
}
#else
static void scannerBegin() {}
static void scannerTick(unsigned long) {}
#endif

void halt() {
  while (1) ;
}

static char command[160];

void setup() {
  Serial.begin(115200);
  delay(1000);

  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

#ifdef DISPLAY_CLASS
  if (display.begin()) {
    display.startFrame();
    display.print("Please wait...");
    display.endFrame();
  }
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

  FILESYSTEM* fs;
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  InternalFS.begin();
  fs = &InternalFS;
  IdentityStore store(InternalFS, "");
#elif defined(ESP32)
  SPIFFS.begin(true);
  fs = &SPIFFS;
  IdentityStore store(SPIFFS, "/identity");
#elif defined(RP2040_PLATFORM)
  LittleFS.begin();
  fs = &LittleFS;
  IdentityStore store(LittleFS, "/identity");
  store.begin();
#else
  #error "need to define filesystem"
#endif
  node_fs = fs;
  if (!store.load("_main", the_mesh.self_id)) {
    MESH_DEBUG_PRINTLN("Generating new keypair");
    the_mesh.self_id = radio_new_identity();   // create new random identity
    int count = 0;
    while (count < 10 && (the_mesh.self_id.pub_key[0] == 0x00 || the_mesh.self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
      the_mesh.self_id = radio_new_identity(); count++;
    }
    store.save("_main", the_mesh.self_id);
  }

  Serial.print("Sensor ID: ");
  mesh::Utils::printHex(Serial, the_mesh.self_id.pub_key, PUB_KEY_SIZE); Serial.println();

  command[0] = 0;

  sensors.begin();

  the_mesh.loadNodeState();
  the_mesh.begin(fs);
  scannerBegin();

#ifdef DISPLAY_CLASS
  ui_task.begin(the_mesh.getNodePrefs(), FIRMWARE_BUILD_DATE, FIRMWARE_VERSION);
#endif

  // send out initial zero hop Advertisement to the mesh
#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvertisement(16000, false);
#endif
}

void loop() {
  int len = strlen(command);
  // `command` must stay NUL-terminated within its bounds. If it ever isn't,
  // strlen() above can return >= sizeof(command) and the loop below would then
  // index past the buffer, so clamp defensively.
  if (len >= (int)sizeof(command)) {
    command[0] = 0;
    len = 0;
  }
  while (Serial.available() && len < sizeof(command)-1) {
    char c = Serial.read();
    if (c != '\n') {
      command[len++] = c;
      command[len] = 0;
    }
    Serial.print(c);
  }
  if (len == sizeof(command)-1) {  // buffer full: treat as a completed line
    command[sizeof(command)-2] = '\r';  // place end-of-line marker inside the buffer
    command[sizeof(command)-1] = 0;     // keep the buffer NUL-terminated
  }

  if (len > 0 && command[len - 1] == '\r') {  // received complete line
    command[len - 1] = 0;  // replace newline with C string null terminator
    char reply[160];
    the_mesh.handleCommand(NULL, 0, command, reply);  // NOTE: there is no sender_timestamp via serial!
    if (reply[0]) {
      Serial.print("  -> "); Serial.println(reply);
    }

    command[0] = 0;  // reset command buffer
  }

  board.loop();   // let the board feed its watchdog, run periodic housekeeping
  the_mesh.syncDay();
  the_mesh.persistTagsIfDue(millis());
  the_mesh.tickHourlyTotals();
  scannerTick(millis());

  the_mesh.loop();
  sensors.loop();
#ifdef DISPLAY_CLASS
  ui_task.loop();
#endif
  rtc_clock.tick();
#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif
}
