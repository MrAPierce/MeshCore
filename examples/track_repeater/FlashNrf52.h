// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#pragma once

// Raw flash backend for FlashLog on the nRF52840 with the SoftDevice running.
//
// The log region is the flash between __tag_log_start and __tag_log_end, set in
// boards/nrf52840_s140_v6_taglog.ld. The Adafruit flash driver is not used for writes: its cache
// erases and rewrites a whole 4 KB page on every flush. This calls the SoftDevice directly, which
// programs one 16-byte slot per record and erases a page only when the log wraps.
//
// The SoftDevice reports each finished flash operation to flash_nrf5x_event_cb(), and the Adafruit
// driver counts those events for its own operations. The build wraps that callback
// (-Wl,--wrap=flash_nrf5x_event_cb), so the events for operations started here are taken here and
// the driver never sees them. Include this header from one source file only.

#include <Arduino.h>
#include <nrf_sdm.h>
#include <nrf_soc.h>
#include "rtos.h"
#include "FlashLog.h"

extern "C" {
extern uint32_t __tag_log_start[];
extern uint32_t __tag_log_end[];
void __real_flash_nrf5x_event_cb(uint32_t event);
}

namespace track_repeater {

static SemaphoreHandle_t nrf_flash_sem = NULL;
static volatile bool nrf_flash_pending = false;
static volatile uint32_t nrf_flash_event = 0;

class NrfFlash {
public:
  uint32_t pageCount() const { return ((uint32_t)__tag_log_end - (uint32_t)__tag_log_start) / LOG_PAGE_BYTES; }

  bool read(uint32_t page, uint32_t offset, uint8_t* out, uint32_t len) const {
    if (page >= pageCount() || offset + len > LOG_PAGE_BYTES) return false;
    memcpy(out, (const void*)(address(page) + offset), len);  // flash is memory-mapped
    return true;
  }

  // The source must be in RAM and word aligned for the SoftDevice, so it is copied first.
  bool program(uint32_t page, uint32_t offset, const uint8_t* in, uint32_t len) {
    if (page >= pageCount() || offset % 4 != 0 || len % 4 != 0 || len == 0 || len > sizeof(_words) ||
        offset + len > LOG_PAGE_BYTES) {
      return false;
    }
    memcpy(_words, in, len);
    return run(false, address(page) + offset, len / 4);
  }

  bool erase(uint32_t page) {
    if (page >= pageCount()) return false;
    return run(true, address(page), 0);
  }

private:
  static uint32_t address(uint32_t page) { return (uint32_t)__tag_log_start + page * LOG_PAGE_BYTES; }

  // Starts one SoftDevice flash operation and waits for its completion event. The SoftDevice accepts one
  // at a time, so BUSY means another operation is running; try again, as the Adafruit driver does.
  bool run(bool isErase, uint32_t addr, uint32_t words) {
    uint8_t sdEnabled = 0;
    sd_softdevice_is_enabled(&sdEnabled);
    if (!sdEnabled) return false;
    if (nrf_flash_sem == NULL) nrf_flash_sem = xSemaphoreCreateBinary();
    if (nrf_flash_sem == NULL) return false;

    for (uint8_t attempt = 0; attempt < 20; attempt++) {
      xSemaphoreTake(nrf_flash_sem, 0);  // drop any token left by an earlier timeout
      uint32_t err;
      // No task switch between starting the operation and marking it ours, so its event cannot be missed.
      vTaskSuspendAll();
      err = isErase ? sd_flash_page_erase(addr / LOG_PAGE_BYTES) : sd_flash_write((uint32_t*)addr, _words, words);
      if (err == NRF_SUCCESS) nrf_flash_pending = true;
      xTaskResumeAll();
      if (err == NRF_SUCCESS) {
        bool got = xSemaphoreTake(nrf_flash_sem, pdMS_TO_TICKS(2000)) == pdTRUE;
        if (got && nrf_flash_event == NRF_EVT_FLASH_OPERATION_SUCCESS) return true;
        nrf_flash_pending = false;
        if (!got) return false;  // no event: the state of the flash is unknown, so let the caller decide
      }
      delay(1);
    }
    return false;
  }

  uint32_t _words[LOG_SLOT_BYTES / 4];
};

}  // namespace track_repeater

// Called in place of flash_nrf5x_event_cb() by the link-time wrap.
extern "C" void __wrap_flash_nrf5x_event_cb(uint32_t event) {
  if (track_repeater::nrf_flash_pending) {
    track_repeater::nrf_flash_pending = false;
    track_repeater::nrf_flash_event = event;
    xSemaphoreGive(track_repeater::nrf_flash_sem);
  } else {
    __real_flash_nrf5x_event_cb(event);
  }
}
