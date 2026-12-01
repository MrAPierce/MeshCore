#pragma once

// Picks the raw flash backend for the build. Other targets get a log with no pages, so the node
// still builds and runs but stores nothing.

#include "FlashLog.h"

#if defined(NRF52_PLATFORM)
#include "FlashNrf52.h"
namespace sensor_node {
struct TagFlash : public NrfFlash {
  bool open() { return true; }
};
}  // namespace sensor_node
#elif defined(ESP32)
#include "FlashEsp32.h"
namespace sensor_node {
struct TagFlash : public EspFlash {};
}  // namespace sensor_node
#else
namespace sensor_node {
struct TagFlash {
  bool open() { return false; }
  uint32_t pageCount() const { return 0; }
  bool read(uint32_t, uint32_t, uint8_t*, uint32_t) const { return false; }
  bool program(uint32_t, uint32_t, const uint8_t*, uint32_t) { return false; }
  bool erase(uint32_t) { return false; }
};
}  // namespace sensor_node
#endif
