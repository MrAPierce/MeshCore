// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

// Everything the track repeater adds to MeshCore's stock repeater. main.cpp is MeshCore's own and only
// differs by a few lines that call into TrackRepeaterMesh, so this header is the Track side of the node.
// Include it from main.cpp only (it holds file-local state).

#include <Arduino.h>
#include <Mesh.h>

#include "../simple_repeater/MyMesh.h"
#include "TagRecord.h"
#include "TagRequest.h"
#include "TagFlash.h"
#include "BleSettings.h"
#include "BleScanner.h"

#if defined(NRF52_PLATFORM)
  #include "rtos.h"
  #define TAG_LOG_LOCK 1
#elif defined(ESP32)
  #include <freertos/FreeRTOS.h>
  #include <freertos/semphr.h>
  #define TAG_LOG_LOCK 1
#endif

static_assert(track_repeater::ROLE_READ_ONLY == PERM_ACL_READ_ONLY, "tag read role must match the ACL");

static const char* BLE_SETTINGS_FILE = "/ble_settings.bin";

// The scanner can report from another task than loop(), and erasing a page takes tens of milliseconds,
// so every use of the tag log is guarded.
#ifdef TAG_LOG_LOCK
static SemaphoreHandle_t tag_log_mutex = NULL;
struct LogLock {
  LogLock() { if (tag_log_mutex) xSemaphoreTake(tag_log_mutex, portMAX_DELAY); }
  ~LogLock() { if (tag_log_mutex) xSemaphoreGive(tag_log_mutex); }
};
#else
struct LogLock {
  LogLock() {}
  ~LogLock() {}
};
#endif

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

// A MeshCore repeater that also listens for BLE tag adverts and keeps them in a flash log. Gateways
// fetch the log with a paged request (see TagRequest.h); nothing is broadcast.
class TrackRepeaterMesh : public MyMesh {
public:
  TrackRepeaterMesh(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
     : MyMesh(board, radio, ms, rng, rtc, tables)
  {
  }

  // Replaces the stock begin(fs) in setup(): loads the scan settings, starts the repeater, finds the
  // tag log in flash and starts the BLE scanner.
  void beginTrack(FILESYSTEM* fs) {
    loadNodeState(fs);
    begin(fs);
    beginTagLog();
    instance() = this;
    track_repeater::scannerBegin(&TrackRepeaterMesh::onTagReport);
  }

  // Called once per pass of loop(), before the repeater's own loop.
  void trackLoop() {
    track_repeater::scannerTick(millis(), ble_settings, getRTCClock()->getCurrentTime());
  }

  // Whether the stock power saving may sleep now. On the nRF52 the sleep is only a wait for the next
  // event (sd_app_evt_wait), which the SoftDevice's own radio scanning carries on through, so it is also
  // used while scanning. Elsewhere sleep stops the BLE radio, so it is skipped while the scanner is on,
  // which is only inside its daylight window.
  bool scanAllowsSleep() const {
#if defined(NRF52_PLATFORM)
    return true;
#else
    return !track_repeater::scannerStatus().on;
#endif
  }

  // Called by the BLE scanner for each matching advert. Returns false when the advert is
  // outside the daylight window, the clock is not trusted, or the log could not be written.
  bool onTagContent(const uint8_t content[track_repeater::TAG_CONTENT_BYTES]) {
    uint32_t now = getRTCClock()->getCurrentTime();
    if (!track_repeater::inScanWindow(ble_settings, now)) return false;
    LogLock lock;
    return log.recordAdvert(now, content);
  }

  void loadNodeState(FILESYSTEM* fs) {
    node_fs = fs;
    uint8_t buf[track_repeater::BLE_SETTINGS_BYTES];
    size_t len = 0;
    if (readNodeFile(fs, BLE_SETTINGS_FILE, buf, sizeof(buf), len)) {
      if (!track_repeater::deserializeBleSettings(buf, len, ble_settings)) {
        Serial.println("ble settings file invalid, using defaults");
      }
    }
  }

  // Finds the tag log in flash. Reads only, so it is safe before the BLE stack starts.
  void beginTagLog() {
#ifdef TAG_LOG_LOCK
    tag_log_mutex = xSemaphoreCreateMutex();
#endif
    LogLock lock;
    if (!flash.open() || !log.begin()) {
      Serial.println("tag log unavailable: no usable flash region");
      return;
    }
    char line[96];
    snprintf(line, sizeof(line), "tag log: %lu pages, %lu records held, capacity %lu",
             (unsigned long)log.pages(), (unsigned long)log.count(), (unsigned long)log.capacity());
    Serial.println(line);
  }

  void saveBleSettings() {
    uint8_t buf[track_repeater::BLE_SETTINGS_BYTES];
    size_t n = track_repeater::serializeBleSettings(ble_settings, buf);
    if (node_fs) writeNodeFile(node_fs, BLE_SETTINGS_FILE, buf, n);
  }

protected:
  track_repeater::BleSettings ble_settings;
  track_repeater::TagFlash flash;
  track_repeater::FlashLog<track_repeater::TagFlash> log{flash};
  FILESYSTEM* node_fs = NULL;

  // The scanner reports through a plain function, so it finds the node through this.
  static TrackRepeaterMesh*& instance() {
    static TrackRepeaterMesh* node = NULL;
    return node;
  }

  static void onTagReport(const uint8_t content[track_repeater::TAG_CONTENT_BYTES]) {
    if (instance()) instance()->onTagContent(content);
  }

  // A tag page request from a client with at least the read-only role. Anything else falls through
  // to the repeater's own requests (including owner info, which shares the request code).
  int handleAppRequest(ClientInfo* sender, uint8_t* payload, size_t payload_len, uint8_t* reply_body, size_t reply_cap) override {
    track_repeater::ScanWindowRequest window;
    if (track_repeater::parseScanWindowRequest(payload, payload_len, window)) {
      if (!track_repeater::canReadTags(sender->permissions & PERM_ACL_ROLE_MASK)) return -1;
      bool changed = false;
      // A sensor with no clock chip loses its time in a power cut, so it takes the gateway's each day.
      uint32_t now = getRTCClock()->getCurrentTime();
      if (track_repeater::shouldSetClock(now, window.unixTime)) {
        getRTCClock()->setCurrentTime(window.unixTime);
        now = getRTCClock()->getCurrentTime();
      }
      if (!track_repeater::applyScanWindow(ble_settings, window, changed)) return -1;
      if (changed) saveBleSettings();
      reply_body[0] = (uint8_t)ble_settings.tzHours;
      reply_body[1] = ble_settings.startHour;
      reply_body[2] = ble_settings.endHour;
      track_repeater::wire::put32(reply_body + 3, now);
      return 7;
    }
    track_repeater::TagPageRequest req;
    if (!track_repeater::parseTagPageRequest(payload, payload_len, req)) return 0;
    if (!track_repeater::canReadTags(sender->permissions & PERM_ACL_ROLE_MASK)) return -1;
    LogLock lock;
    size_t n = log.readPage(req.startTime, req.endTime, req.cursor, reply_body, reply_cap);
    return n == 0 ? -1 : (int)n;
  }

  bool handleAppCommand(uint32_t sender_timestamp, char* command, char* reply) override {
    if (strcmp(command, "ble") == 0 || memcmp(command, "ble ", 4) == 0) {
      const char* args = command + 3;
      while (*args == ' ') args++;
      if (*args == 0) {
        strcpy(reply, "ERR usage: ble on|off|hours|tz|interval|duration|status");
        return true;
      }
      bool handled = track_repeater::applyBleCommand(ble_settings, args, reply, 80);
      if (handled && strcmp(reply, "OK") == 0) saveBleSettings();
      return handled;
    }
    if (strcmp(command, "tags") == 0) {
      LogLock lock;
      track_repeater::TagRecord oldest{}, newest{};
      bool hasOldest = log.oldestRecord(oldest);
      bool hasNewest = log.newestRecord(newest);
      snprintf(reply, 160, "tags n=%lu cap=%lu pages=%lu/%lu evicted=%lu erases=%lu fails=%lu oldest=%lu newest=%lu",
               (unsigned long)log.count(), (unsigned long)log.capacity(),
               (unsigned long)log.pagesInUse(), (unsigned long)log.pages(),
               (unsigned long)log.pagesEvicted(), (unsigned long)log.pagesErased(), (unsigned long)log.writeFailures(),
               (unsigned long)(hasOldest ? oldest.time : 0), (unsigned long)(hasNewest ? newest.time : 0));
      return true;
    }
    if (strcmp(command, "tags erase") == 0) {
      LogLock lock;
      strcpy(reply, log.eraseAll() ? "OK" : "ERR erase failed");
      return true;
    }
#ifdef TAGLOG_SELFTEST
    // Test builds only: "tags inject <n>" appends n synthetic records after the newest one.
    if (memcmp(command, "tags inject ", 12) == 0) {
      long n = atol(command + 12);
      if (n < 1 || n > 70000) {
        strcpy(reply, "ERR usage: tags inject <1..70000>");
        return true;
      }
      LogLock lock;
      track_repeater::TagRecord newest{};
      uint32_t t = log.newestRecord(newest) ? newest.time + 1 : getRTCClock()->getCurrentTime();
      uint8_t c[track_repeater::TAG_CONTENT_BYTES];
      long ok = 0;
      for (long i = 0; i < n; i++) {
        for (size_t b = 0; b < sizeof(c); b++) c[b] = (uint8_t)(t + b);
        if (log.recordAdvert(t, c)) ok++;
        t++;
      }
      snprintf(reply, 160, "injected %ld of %ld, next time %lu", ok, n, (unsigned long)t);
      return true;
    }
#endif
    if (strcmp(command, "sensor status") == 0) {
      track_repeater::ScanStatus st = track_repeater::scannerStatus();
      const char* why = track_repeater::scanReason(ble_settings, st.on, getRTCClock()->getCurrentTime());
      LogLock lock;
      snprintf(reply, 160, "sensor fw=%s scan=%s why=%s seen=%lu match=%lu drop=%lu tags=%lu up=%lus",
               FIRMWARE_VERSION, st.on ? "on" : "off", why,
               (unsigned long)st.counts.seen, (unsigned long)st.counts.matched,
               (unsigned long)st.counts.dropped, (unsigned long)log.count(),
               (unsigned long)(millis() / 1000));
      return true;
    }
    return false;
  }
};
