#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sensor_node {

// Manufacturer IDs used by tag adverts (plan/advert-set-plan.md).
constexpr uint16_t TAG_SET_A_COMPANY_ID = 0x004C;  // Apple, OpenHaystack-style payload
constexpr uint8_t TAG_SET_A_OFFLINE_TYPE = 0x12;
constexpr uint8_t TAG_SET_A_OFFLINE_LEN = 0x19;
constexpr uint16_t TAG_SET_B_COMPANY_ID = 0xFFFF;  // placeholder until a SIG ID is assigned

// True when the advert's AD structures carry manufacturer data for Set A or Set B.
// A malformed length ends the walk without a match.
inline bool isTagAdvert(const uint8_t* adv, size_t len) {
  size_t i = 0;
  while (i < len) {
    uint8_t fieldLen = adv[i];
    if (fieldLen == 0 || i + 1 + fieldLen > len) break;
    if (adv[i + 1] == 0xFF && fieldLen >= 3) {
      uint16_t company = (uint16_t)(adv[i + 2] | (adv[i + 3] << 8));
      if (company == TAG_SET_B_COMPANY_ID) return true;
      if (company == TAG_SET_A_COMPANY_ID && fieldLen >= 5 &&
          adv[i + 4] == TAG_SET_A_OFFLINE_TYPE && adv[i + 5] == TAG_SET_A_OFFLINE_LEN) {
        return true;
      }
    }
    i += 1 + fieldLen;
  }
  return false;
}

}  // namespace sensor_node
