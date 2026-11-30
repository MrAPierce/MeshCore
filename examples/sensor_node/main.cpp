#include "../simple_sensor/SensorMesh.h"
#include "TagLog.h"
#include "DayStorage.h"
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
    return days.recordAdvert(now, mac);
  }

  sensor_node::BleSettings& bleSettings() { return ble_settings; }

  // Request payload (little-endian): u32 startHour, u32 endHour, u16 cursor.
  uint8_t handleAppRequest(uint8_t perms, uint8_t req_type, const uint8_t* payload, size_t payload_len, uint8_t* reply) override {
    if (req_type != REQ_TYPE_GET_TAG_PAGE || (perms & PERM_ACL_ROLE_MASK) < PERM_ACL_READ_ONLY || payload_len < 10) return 0;
    uint32_t startHour = payload[0] | (payload[1] << 8) | (payload[2] << 16) | ((uint32_t)payload[3] << 24);
    uint32_t endHour = payload[4] | (payload[5] << 8) | (payload[6] << 16) | ((uint32_t)payload[7] << 24);
    uint16_t cursor = payload[8] | (payload[9] << 8);
    size_t n = days.writePage(startHour, endHour, cursor, reply + 4, MAX_PACKET_PAYLOAD - 4);
    return n == 0 ? 0 : 4 + n;
  }

  void loadNodeState(FILESYSTEM* fs) {
    node_fs = fs;
    days.begin(fs);
    uint8_t buf[sensor_node::BLE_SETTINGS_BYTES];
    size_t len = 0;
    if (sensor_node::readNodeFile(fs, BLE_SETTINGS_FILE, buf, sizeof(buf), len)) {
      if (!sensor_node::deserializeBleSettings(buf, len, ble_settings)) {
        Serial.println("ble settings file invalid, using defaults");
      }
    }
    days.load();
  }

  void saveBleSettings() {
    uint8_t buf[sensor_node::BLE_SETTINGS_BYTES];
    size_t n = sensor_node::serializeBleSettings(ble_settings, buf);
    if (node_fs) sensor_node::writeNodeFile(node_fs, BLE_SETTINGS_FILE, buf, n);
  }

  // Hourly total across all tags for one UTC hour. Zero when the day is not held.
  uint32_t hourTotalFor(uint32_t hour) { return days.hourTotal(hour); }

  void syncDay() { days.syncDay(getRTCClock()->getCurrentTime()); }
  void persistTagsIfDue(unsigned long nowMs) { days.persistIfDue(nowMs); }

  // Appends one hourly total for every UTC hour that has finished since the last call.
  // Hours with no tags record 0. The first call after boot rebuilds recent hours from the day files.
  void tickHourlyTotals() {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (now < sensor_node::CLOCK_FLOOR_UNIX) return;
    uint32_t currentHour = now / SECS_PER_HOUR;
    if (!totals_started) {
      next_total_hour = sensor_node::hourlySeriesStart(currentHour, days.oldestDay() * 24, days.dayCount() > 0, HOURLY_SERIES_SLOTS);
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
  sensor_node::DayStorage days;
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
      snprintf(reply, 80, "tags day=%lu n=%u days=%u/%u evicted_days=%lu oldest_day=%lu",
               (unsigned long)days.currentDay(), (unsigned)days.currentCount(),
               (unsigned)days.dayCount(), (unsigned)sensor_node::RETAINED_DAYS,
               (unsigned long)days.evictedDays(), (unsigned long)days.oldestDay());
      return true;
    }
    if (strcmp(command, "sensor status") == 0) {
      sensor_node::ScanStatus st = sensor_node::scannerStatus();
      const char* why = sensor_node::scanReason(ble_settings, st.on, getRTCClock()->getCurrentTime());
      snprintf(reply, 160, "sensor fw=%s scan=%s why=%s seen=%lu match=%lu drop=%lu tags=%u up=%lus",
               FIRMWARE_VERSION, st.on ? "on" : "off", why,
               (unsigned long)st.counts.seen, (unsigned long)st.counts.matched,
               (unsigned long)st.counts.dropped, (unsigned)days.currentCount(),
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
static void onTagMac(const uint8_t mac[6]) {
  the_mesh.onTagAdvert(mac);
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
  sensor_node::scannerBegin(onTagMac);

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
