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
