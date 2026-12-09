// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

#include <bluefruit.h>
#include "BleSettings.h"
#include "TagScanner.h"

namespace track_repeater {

static TagReportFn nrf_report_fn = nullptr;
static bool nrf_scanner_on = false;
static uint16_t nrf_interval_ms = 0;
static uint16_t nrf_duration_ms = 0;
static unsigned long nrf_next_check_ms = 0;
static ScanCounters nrf_counts;

// Reports are queued from the SoftDevice and delivered in loop() context.
// The library does not resume scanning after a delivered report, so resume here
// unless the scanner was stopped while the report was queued.
static void nrfOnScanReport(ble_gap_evt_adv_report_t* report) {
  if (!nrf_scanner_on) return;
  nrf_counts.seen++;
  uint8_t content[TAG_CONTENT_BYTES];
  if (tagAdvertContent(report->data.p_data, report->data.len, content)) {
    nrf_counts.matched++;
    nrf_report_fn(content);
  }
  Bluefruit.Scanner.resume();
}

static ScanStatus scannerStatus() {
  ScanStatus st;
  st.on = nrf_scanner_on;
  st.counts = nrf_counts;
  return st;
}

static void scannerBegin(TagReportFn fn) {
  nrf_report_fn = fn;
  Bluefruit.autoConnLed(false);  // the scanner would otherwise blink the connection LED
  if (!Bluefruit.begin(0, 1)) {
    Serial.println("BLE scanner: SoftDevice init failed");
    return;
  }
  Bluefruit.Scanner.setRxCallback(nrfOnScanReport);
}

// Runs once a second: scan only inside the daylight window, and restart when
// the interval or duration changes. Passive scanning is the library default.
static void scannerTick(unsigned long nowMs, const BleSettings& s, uint32_t nowUnix) {
  if ((long)(nowMs - nrf_next_check_ms) < 0) return;
  nrf_next_check_ms = nowMs + 1000;

  bool want = inScanWindow(s, nowUnix);
  bool changed = s.intervalMs != nrf_interval_ms || s.durationMs != nrf_duration_ms;

  if (nrf_scanner_on && (!want || changed)) {
    Bluefruit.Scanner.stop();
    nrf_scanner_on = false;
  }
  if (want && !nrf_scanner_on) {
    Bluefruit.Scanner.setIntervalMS(s.intervalMs, s.durationMs);
    nrf_interval_ms = s.intervalMs;
    nrf_duration_ms = s.durationMs;
    nrf_scanner_on = Bluefruit.Scanner.start(0);
  }
}

}  // namespace track_repeater
