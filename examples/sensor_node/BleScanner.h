#pragma once

#include <stdint.h>
#include "BleSettings.h"
#include "TagScanner.h"

namespace sensor_node {

// Called once per matching advert with the advertiser MAC, LSB-first on every platform.
typedef void (*TagReportFn)(const uint8_t mac[6]);

}  // namespace sensor_node

#if defined(NRF52_PLATFORM)
#include "BleScannerNrf52.h"
#elif defined(ESP32)
#include "BleScannerEsp32.h"
#else
namespace sensor_node {
static void scannerBegin(TagReportFn) {}
static void scannerTick(unsigned long, const BleSettings&, uint32_t) {}
}  // namespace sensor_node
#endif
