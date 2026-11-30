#include "../simple_sensor/SensorMesh.h"
#include "TagRing.h"
#include "BleSettings.h"
#include "BleScanner.h"

#ifdef DISPLAY_CLASS
  #include "../simple_sensor/UITask.h"
  static UITask ui_task(display);
#endif

static const char* BLE_SETTINGS_FILE = "/ble_settings.bin";
constexpr uint8_t REQ_TYPE_GET_TAG_PAGE = 0x07;   // SensorMesh uses 0x00-0x06 and 0x08-0x09
constexpr int HOURLY_SERIES_SLOTS = 24 * 14;      // built-in hourly-total series, two weeks
constexpr uint32_t SECS_PER_HOUR = 3600;
static const char* TAG_RING_FILE = "/tg_ring.bin";
static const char* TAG_INDEX_FILE = "/tg_index.bin";
// The index is saved at most this often while dirty, so a reset can lose up to this much ring state.
constexpr unsigned long TAG_SAVE_INTERVAL_MS = 10UL * 60UL * 1000UL;
// Free flash kept back for the other stores. Placeholder until measured on each board.
constexpr uint32_t TAG_FLASH_RESERVE_BYTES = 64UL * 1024UL;

static bool readNodeFile(FILESYSTEM* fs, const char* path, uint8_t* buf, size_t cap, size_t& len) {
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

static File createNodeFile(FILESYSTEM* fs, const char* path) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  fs->remove(path);
  return fs->open(path, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  return fs->open(path, "w");
#else
  return fs->open(path, "w", true);
#endif
}

static bool writeNodeFile(FILESYSTEM* fs, const char* path, const uint8_t* buf, size_t len) {
  File file = createNodeFile(fs, path);
  if (!file) return false;
  bool ok = file.write(buf, len) == len;
  file.close();
  return ok;
}

static size_t ringFileBytes(FILESYSTEM* fs) {
  if (!fs->exists(TAG_RING_FILE)) return 0;
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  File file = fs->open(TAG_RING_FILE, FILE_O_WRITE);
#else
  File file = fs->open(TAG_RING_FILE, "r+");
#endif
  size_t n = file ? file.size() : 0;
  file.close();
  return n;
}

// Pre-sizes the ring file so every slot write lands inside the file.
static bool createRingFile(FILESYSTEM* fs, uint32_t capacity) {
  File file = createNodeFile(fs, TAG_RING_FILE);
  if (!file) return false;
  uint8_t zeros[64] = {0};
  size_t remaining = (size_t)capacity * sensor_node::TAG_RECORD_BYTES;
  bool ok = true;
  while (ok && remaining > 0) {
    size_t n = remaining < sizeof(zeros) ? remaining : sizeof(zeros);
    ok = file.write(zeros, n) == n;
    remaining -= n;
  }
  file.close();
  return ok;
}

// Free flash for the ring. nRF52 and STM32 have no verified free-space call here, so they report 0 and no ring is created.
static uint32_t fsFreeBytes(FILESYSTEM* fs) {
  (void)fs;
#if defined(ESP32)
  return SPIFFS.totalBytes() > SPIFFS.usedBytes() ? SPIFFS.totalBytes() - SPIFFS.usedBytes() : 0;
#elif defined(RP2040_PLATFORM)
  return LittleFS.totalBytes() > LittleFS.usedBytes() ? LittleFS.totalBytes() - LittleFS.usedBytes() : 0;
#else
  return 0;
#endif
}

// Slot reads and writes against the ring file. Each call opens the file, so no handle is kept between adverts.
class RingFileIo {
public:
  void setFs(FILESYSTEM* fs) { this->fs = fs; }

  bool readSlot(uint32_t slot, uint8_t* out) {
    if (!fs) return false;
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
    File file = fs->open(TAG_RING_FILE, FILE_O_WRITE);
#else
    File file = fs->open(TAG_RING_FILE, "r+");
#endif
    if (!file) return false;
    bool ok = file.seek(slot * sensor_node::TAG_RECORD_BYTES) && file.read(out, sensor_node::TAG_RECORD_BYTES) == sensor_node::TAG_RECORD_BYTES;
    file.close();
    return ok;
  }

  bool writeSlot(uint32_t slot, const uint8_t* in) {
    if (!fs) return false;
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
    File file = fs->open(TAG_RING_FILE, FILE_O_WRITE);
#else
    File file = fs->open(TAG_RING_FILE, "r+");
#endif
    if (!file) return false;
    bool ok = file.seek(slot * sensor_node::TAG_RECORD_BYTES) && file.write(in, sensor_node::TAG_RECORD_BYTES) == sensor_node::TAG_RECORD_BYTES;
    file.close();
    return ok;
  }

private:
  FILESYSTEM* fs = NULL;
};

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
  // outside the daylight window, the clock is not trusted, or the ring could not be written.
  bool onTagContent(const uint8_t content[sensor_node::TAG_CONTENT_BYTES]) {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (!sensor_node::inScanWindow(ble_settings, now)) return false;
    if (!ring.recordAdvert(now, content)) return false;
    index_dirty = true;
    return true;
  }

  sensor_node::BleSettings& bleSettings() { return ble_settings; }

  // Request payload (little-endian): u32 startTime, u32 endTime (Unix seconds, end exclusive), u16 cursor.
  uint8_t handleAppRequest(uint8_t perms, uint8_t req_type, const uint8_t* payload, size_t payload_len, uint8_t* reply) override {
    if (req_type != REQ_TYPE_GET_TAG_PAGE || (perms & PERM_ACL_ROLE_MASK) < PERM_ACL_READ_ONLY || payload_len < 10) return 0;
    uint32_t startTime = sensor_node::wire::get32(payload);
    uint32_t endTime = sensor_node::wire::get32(payload + 4);
    uint32_t cursor = sensor_node::wire::get16(payload + 8);
    size_t n = ring.readPage(startTime, endTime, cursor, reply + 4, MAX_PACKET_PAYLOAD - 4);
    return n == 0 ? 0 : 4 + n;
  }

  void loadNodeState(FILESYSTEM* fs) {
    node_fs = fs;
    ring_io.setFs(fs);
    uint8_t buf[sensor_node::BLE_SETTINGS_BYTES];
    size_t len = 0;
    if (readNodeFile(fs, BLE_SETTINGS_FILE, buf, sizeof(buf), len)) {
      if (!sensor_node::deserializeBleSettings(buf, len, ble_settings)) {
        Serial.println("ble settings file invalid, using defaults");
      }
    }
    loadRing();
  }

  // The index holds the ring capacity. A missing or invalid index, or a ring file that is not
  // the size the index expects, starts an empty ring sized to the free flash at this point.
  void loadRing() {
    sensor_node::TagRingIndex idx;
    uint8_t buf[sensor_node::TagRingIndex::BYTES];
    size_t len = 0;
    if (readNodeFile(node_fs, TAG_INDEX_FILE, buf, sizeof(buf), len) && idx.deserialize(buf, len) &&
        ringFileBytes(node_fs) == (size_t)idx.capacity * sensor_node::TAG_RECORD_BYTES) {
      ring.setIndex(idx);
      return;
    }
    uint32_t capacity = sensor_node::ringSlotsForFreeBytes(fsFreeBytes(node_fs), TAG_FLASH_RESERVE_BYTES);
    if (capacity == 0 || !createRingFile(node_fs, capacity)) {
      Serial.println("tag ring not created: no free flash or write failed");
      return;
    }
    idx.capacity = capacity;
    ring.setIndex(idx);
    saveRingIndex();
  }

  void saveRingIndex() {
    uint8_t buf[sensor_node::TagRingIndex::BYTES];
    size_t n = ring.index().serialize(buf, sizeof(buf));
    if (n > 0 && writeNodeFile(node_fs, TAG_INDEX_FILE, buf, n)) index_dirty = false;
  }

  void saveBleSettings() {
    uint8_t buf[sensor_node::BLE_SETTINGS_BYTES];
    size_t n = sensor_node::serializeBleSettings(ble_settings, buf);
    if (node_fs) writeNodeFile(node_fs, BLE_SETTINGS_FILE, buf, n);
  }

  // Records in the ring for one UTC hour.
  uint32_t hourTotalFor(uint32_t hour) {
    uint32_t n = 0;
    return ring.countRange(hour * SECS_PER_HOUR, (hour + 1) * SECS_PER_HOUR, n) ? n : 0;
  }

  void persistTagsIfDue(unsigned long nowMs) {
    if (!index_dirty || nowMs - last_index_save_ms < TAG_SAVE_INTERVAL_MS) return;
    last_index_save_ms = nowMs;
    saveRingIndex();
  }

  // Appends one hourly total for every UTC hour that has finished since the last call.
  // Hours with no tags record 0. The first call after boot rebuilds recent hours from the ring.
  void tickHourlyTotals() {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (now < sensor_node::CLOCK_FLOOR_UNIX) return;
    uint32_t currentHour = now / SECS_PER_HOUR;
    if (!totals_started) {
      sensor_node::TagRecord oldest{};
      bool hasRecords = ring.oldestRecord(oldest);
      next_total_hour = sensor_node::hourlySeriesStart(currentHour, hasRecords, oldest.time / SECS_PER_HOUR, HOURLY_SERIES_SLOTS);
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
  RingFileIo ring_io;
  sensor_node::TagRing<RingFileIo> ring{ring_io};
  bool index_dirty = false;
  unsigned long last_index_save_ms = 0;
  FILESYSTEM* node_fs = NULL;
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
      sensor_node::TagRecord oldest{}, newest{};
      bool hasOldest = ring.oldestRecord(oldest);
      bool hasNewest = ring.newestRecord(newest);
      const sensor_node::TagRingIndex& idx = ring.index();
      snprintf(reply, 160, "tags n=%lu cap=%lu overwritten=%lu oldest=%lu newest=%lu",
               (unsigned long)idx.count, (unsigned long)idx.capacity, (unsigned long)idx.overwritten,
               (unsigned long)(hasOldest ? oldest.time : 0), (unsigned long)(hasNewest ? newest.time : 0));
      return true;
    }
    if (strcmp(command, "sensor status") == 0) {
      sensor_node::ScanStatus st = sensor_node::scannerStatus();
      const char* why = sensor_node::scanReason(ble_settings, st.on, getRTCClock()->getCurrentTime());
      snprintf(reply, 160, "sensor fw=%s scan=%s why=%s seen=%lu match=%lu drop=%lu tags=%u up=%lus",
               FIRMWARE_VERSION, st.on ? "on" : "off", why,
               (unsigned long)st.counts.seen, (unsigned long)st.counts.matched,
               (unsigned long)st.counts.dropped, (unsigned)ring.index().count,
               (unsigned long)(millis() / 1000));
      return true;
    }
    return false;
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;

SensorNodeMesh the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

// Called by the BLE scanner for each matching advert.
static void onTagReport(const uint8_t content[sensor_node::TAG_CONTENT_BYTES]) {
  the_mesh.onTagContent(content);
}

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

  the_mesh.loadNodeState(fs);
  the_mesh.begin(fs);
  sensor_node::scannerBegin(onTagReport);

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
  the_mesh.persistTagsIfDue(millis());
  the_mesh.tickHourlyTotals();
  sensor_node::scannerTick(millis(), the_mesh.bleSettings(), rtc_clock.getCurrentTime());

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
