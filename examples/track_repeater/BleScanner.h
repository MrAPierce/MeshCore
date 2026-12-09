// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

#include <stdint.h>
#include "BleSettings.h"
#include "TagScanner.h"

namespace track_repeater {

// Called once per matching advert with the Set B content (TAG_CONTENT_BYTES). The caller stamps the time.
typedef void (*TagReportFn)(const uint8_t content[TAG_CONTENT_BYTES]);

// Counts since boot. seen = every advert delivered by the stack, matched = passed the
// tag filter, dropped = matched but lost before reaching TagReportFn.
struct ScanCounters {
  uint32_t seen;
  uint32_t matched;
  uint32_t dropped;

  ScanCounters() : seen(0), matched(0), dropped(0) {}
};

struct ScanStatus {
  bool on;
  ScanCounters counts;

  ScanStatus() : on(false) {}
};

}  // namespace track_repeater

#if defined(NRF52_PLATFORM)
#include "BleScannerNrf52.h"
#elif defined(ESP32)
#include "BleScannerEsp32.h"
#else
namespace track_repeater {
static void scannerBegin(TagReportFn) {}
static void scannerTick(unsigned long, const BleSettings&, uint32_t) {}
static ScanStatus scannerStatus() { return ScanStatus(); }
}  // namespace track_repeater
#endif
