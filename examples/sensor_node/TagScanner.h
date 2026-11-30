#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sensor_node {

// Our custom manufacturer ID (plan/advert-set-plan.md, Set B). 0xFFFF is a placeholder
// until a Bluetooth SIG ID is assigned.
constexpr uint16_t TAG_CUSTOM_COMPANY_ID = 0xFFFF;

// True when the advert's AD structures carry manufacturer data with our custom company ID.
// Other company IDs, including Apple 0x004C, are ignored. A malformed length ends the walk.
inline bool isTagAdvert(const uint8_t* adv, size_t len) {
  size_t i = 0;
  while (i < len) {
    uint8_t fieldLen = adv[i];
    if (fieldLen == 0 || i + 1 + fieldLen > len) break;
    if (adv[i + 1] == 0xFF && fieldLen >= 3) {
      uint16_t company = (uint16_t)(adv[i + 2] | (adv[i + 3] << 8));
      if (company == TAG_CUSTOM_COMPANY_ID) return true;
    }
    i += 1 + fieldLen;
  }
  return false;
}

}  // namespace sensor_node
