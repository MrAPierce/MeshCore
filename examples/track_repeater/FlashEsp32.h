// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

// Raw flash backend for FlashLog on the ESP32, using a data partition labelled "taglog"
// (custom subtype 0x40, defined in boards/track_repeater_8mb.csv). Without that partition the log
// is simply unavailable, and the node still scans and answers other requests.

#include <esp_partition.h>
#include "FlashLog.h"

namespace track_repeater {

class EspFlash {
public:
  bool open() {
    _part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "taglog");
    return _part != NULL;
  }

  uint32_t pageCount() const { return _part ? _part->size / LOG_PAGE_BYTES : 0; }

  bool read(uint32_t page, uint32_t offset, uint8_t* out, uint32_t len) const {
    if (!_part || page >= pageCount() || offset + len > LOG_PAGE_BYTES) return false;
    return esp_partition_read(_part, page * LOG_PAGE_BYTES + offset, out, len) == ESP_OK;
  }

  bool program(uint32_t page, uint32_t offset, const uint8_t* in, uint32_t len) {
    if (!_part || page >= pageCount() || offset % 4 != 0 || len % 4 != 0 || offset + len > LOG_PAGE_BYTES) return false;
    return esp_partition_write(_part, page * LOG_PAGE_BYTES + offset, in, len) == ESP_OK;
  }

  bool erase(uint32_t page) {
    if (!_part || page >= pageCount()) return false;
    return esp_partition_erase_range(_part, page * LOG_PAGE_BYTES, LOG_PAGE_BYTES) == ESP_OK;
  }

private:
  const esp_partition_t* _part = NULL;
};

}  // namespace track_repeater
