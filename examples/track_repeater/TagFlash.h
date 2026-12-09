// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

// Picks the raw flash backend for the build. Other targets get a log with no pages, so the node
// still builds and runs but stores nothing.

#include "FlashLog.h"

#if defined(NRF52_PLATFORM)
#include "FlashNrf52.h"
namespace track_repeater {
struct TagFlash : public NrfFlash {
  bool open() { return true; }
};
}  // namespace track_repeater
#elif defined(ESP32)
#include "FlashEsp32.h"
namespace track_repeater {
struct TagFlash : public EspFlash {};
}  // namespace track_repeater
#else
namespace track_repeater {
struct TagFlash {
  bool open() { return false; }
  uint32_t pageCount() const { return 0; }
  bool read(uint32_t, uint32_t, uint8_t*, uint32_t) const { return false; }
  bool program(uint32_t, uint32_t, const uint8_t*, uint32_t) { return false; }
  bool erase(uint32_t) { return false; }
};
}  // namespace track_repeater
#endif
