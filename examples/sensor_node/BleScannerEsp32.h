#pragma once

#include <string.h>
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include "BleSettings.h"
#include "TagScanner.h"

namespace sensor_node {

static TagReportFn esp_report_fn = nullptr;
static BLEScan* esp_scan = nullptr;
static bool esp_scanner_on = false;
static uint16_t esp_interval_ms = 0;
static uint16_t esp_duration_ms = 0;
static unsigned long esp_next_check_ms = 0;

// Bluedroid calls onResult from the BLE task, so it only copies the MAC into this
// ring buffer. scannerTick() delivers the MACs from the main loop context.
static const uint8_t ESP_QUEUE_LEN = 16;
static uint8_t esp_queue[ESP_QUEUE_LEN][6];
static uint8_t esp_q_head = 0;  // next write slot
static uint8_t esp_q_tail = 0;  // next read slot
static portMUX_TYPE esp_queue_mux = portMUX_INITIALIZER_UNLOCKED;
static ScanCounters esp_counts;  // guarded by esp_queue_mux

class EspTagAdvertCallbacks : public BLEAdvertisedDeviceCallbacks {
public:
  void onResult(BLEAdvertisedDevice dev) override {
    bool tag = isTagAdvert(dev.getPayload(), dev.getPayloadLength());

    // Bluedroid stores the address MSB-first, the nRF52 path is LSB-first. Reverse it
    // so the same advertiser produces the same MAC on both platforms.
    uint8_t mac[6] = {0};
    if (tag) {
      BLEAddress addr = dev.getAddress();
      const uint8_t* native = *addr.getNative();
      for (int i = 0; i < 6; i++) mac[i] = native[5 - i];
    }

    portENTER_CRITICAL(&esp_queue_mux);
    esp_counts.seen++;
    if (tag) {
      esp_counts.matched++;
      uint8_t next = (esp_q_head + 1) % ESP_QUEUE_LEN;
      if (next != esp_q_tail) {  // queue full: drop the newest advert
        memcpy(esp_queue[esp_q_head], mac, 6);
        esp_q_head = next;
      } else {
        esp_counts.dropped++;
      }
    }
    portEXIT_CRITICAL(&esp_queue_mux);
  }
};

static EspTagAdvertCallbacks esp_callbacks;

static ScanStatus scannerStatus() {
  ScanStatus st;
  st.on = esp_scanner_on;
  portENTER_CRITICAL(&esp_queue_mux);
  st.counts = esp_counts;
  portEXIT_CRITICAL(&esp_queue_mux);
  return st;
}

static void espDrainQueue() {
  for (;;) {
    uint8_t mac[6];
    portENTER_CRITICAL(&esp_queue_mux);
    bool have = esp_q_tail != esp_q_head;
    if (have) {
      memcpy(mac, esp_queue[esp_q_tail], 6);
      esp_q_tail = (esp_q_tail + 1) % ESP_QUEUE_LEN;
    }
    portEXIT_CRITICAL(&esp_queue_mux);
    if (!have) return;
    esp_report_fn(mac);
  }
}

static void scannerBegin(TagReportFn fn) {
  esp_report_fn = fn;
  BLEDevice::init("");
  esp_scan = BLEDevice::getScan();
  // wantDuplicates: every advert counts, and the library keeps no result map.
  esp_scan->setAdvertisedDeviceCallbacks(&esp_callbacks, true);
  esp_scan->setActiveScan(false);  // passive: listen only, no scan requests
}

// Runs every loop to drain MACs, and once a second to gate the scanner on the
// daylight window and restart it when the interval or duration changes.
static void scannerTick(unsigned long nowMs, const BleSettings& s, uint32_t nowUnix) {
  espDrainQueue();

  if ((long)(nowMs - esp_next_check_ms) < 0) return;
  esp_next_check_ms = nowMs + 1000;

  bool want = inScanWindow(s, nowUnix);
  bool changed = s.intervalMs != esp_interval_ms || s.durationMs != esp_duration_ms;

  if (esp_scanner_on && (!want || changed)) {
    esp_scan->stop();
    esp_scanner_on = false;
  }
  if (want && !esp_scanner_on) {
    esp_scan->setInterval(s.intervalMs);
    esp_scan->setWindow(s.durationMs);
    esp_interval_ms = s.intervalMs;
    esp_duration_ms = s.durationMs;
    esp_scanner_on = esp_scan->start(0, nullptr, false);  // duration 0 = scan until stopped
  }
}

}  // namespace sensor_node
