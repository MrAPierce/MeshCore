// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "TagRecord.h"

namespace track_repeater {

// Default in-play manufacturer ID for the tag advert. Replace once a Bluetooth SIG ID is assigned.
constexpr uint16_t TAG_CUSTOM_COMPANY_ID = 0x0505;

// Copies the Set B content (TAG_CONTENT_BYTES after the company ID) from the advert's manufacturer
// data. Returns false unless the advert carries our company ID with exactly that content length.
// Other company IDs, including Apple 0x004C, are ignored. A malformed length ends the walk.
inline bool tagAdvertContent(const uint8_t* adv, size_t len, uint8_t out[TAG_CONTENT_BYTES]) {
  size_t i = 0;
  while (i < len) {
    uint8_t fieldLen = adv[i];
    if (fieldLen == 0 || i + 1 + fieldLen > len) break;
    // fieldLen counts the type byte, the 2-byte company ID, and the content.
    if (adv[i + 1] == 0xFF && fieldLen == 3 + TAG_CONTENT_BYTES) {
      uint16_t company = (uint16_t)(adv[i + 2] | (adv[i + 3] << 8));
      if (company == TAG_CUSTOM_COMPANY_ID) {
        memcpy(out, adv + i + 4, TAG_CONTENT_BYTES);
        return true;
      }
    }
    i += 1 + fieldLen;
  }
  return false;
}

}  // namespace track_repeater
