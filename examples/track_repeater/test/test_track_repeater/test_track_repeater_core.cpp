// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Track contributors
//
// This file is part of Track. It is free software: you can redistribute it and/or modify it under the
// terms of the GNU General Public License as published by the Free Software Foundation, either version
// 3 of the License, or (at your option) any later version. It is distributed in the hope that it will be
// useful, but WITHOUT ANY WARRANTY. See <https://www.gnu.org/licenses/>.

#include <gtest/gtest.h>
#include <vector>
#include "../../TagRecord.h"
#include "../../TagRequest.h"
#include "../../FlashLog.h"
#include "../../BleSettings.h"
#include "../../TagScanner.h"

using namespace track_repeater;

// 2026-12-01 10:00:00 UTC, comfortably above the clock floor.
static const uint32_t T0 = 1796119200UL;

// RAM flash that behaves like the real parts: erased bytes read 0xFF, programming only clears bits,
// and a 4-byte word may be programmed once between erases (the nRF52840 allows two).
struct SimFlash {
    std::vector<uint8_t> data;
    std::vector<uint8_t> wordWrites;
    std::vector<int> erasesPerPage;
    uint32_t pages;
    int eraseCount = 0;
    int failErasesLeft = 0;      // the next n erases fail and change nothing
    int failProgramsLeft = 0;    // the next n programs fail and change nothing
    int tearNextProgramAt = -1;  // the next program writes only this many bytes, then fails

    explicit SimFlash(uint32_t n)
        : data(n * LOG_PAGE_BYTES, 0xFF), wordWrites(n * LOG_PAGE_BYTES / 4, 0), erasesPerPage(n, 0), pages(n) {}

    uint32_t pageCount() const { return pages; }
    bool read(uint32_t page, uint32_t offset, uint8_t* out, uint32_t len) const {
        if (page >= pages || offset + len > LOG_PAGE_BYTES) return false;
        memcpy(out, &data[page * LOG_PAGE_BYTES + offset], len);
        return true;
    }
    bool program(uint32_t page, uint32_t offset, const uint8_t* in, uint32_t len) {
        EXPECT_LT(page, pages);
        EXPECT_EQ(0u, offset % 4);
        EXPECT_EQ(0u, len % 4);
        EXPECT_LE(offset + len, LOG_PAGE_BYTES);
        if (failProgramsLeft > 0) {
            failProgramsLeft--;
            return false;
        }
        uint32_t n = len;
        bool torn = false;
        if (tearNextProgramAt >= 0) {
            n = (uint32_t)tearNextProgramAt;
            tearNextProgramAt = -1;
            torn = true;
        }
        for (uint32_t i = 0; i < n; i++) data[page * LOG_PAGE_BYTES + offset + i] &= in[i];
        for (uint32_t w = offset / 4; w < (offset + n + 3) / 4; w++) {
            EXPECT_LE(++wordWrites[page * (LOG_PAGE_BYTES / 4) + w], 1) << "word programmed twice without an erase";
        }
        return !torn;
    }
    bool erase(uint32_t page) {
        if (failErasesLeft > 0) {
            failErasesLeft--;
            return false;
        }
        memset(&data[page * LOG_PAGE_BYTES], 0xFF, LOG_PAGE_BYTES);
        memset(&wordWrites[page * (LOG_PAGE_BYTES / 4)], 0, LOG_PAGE_BYTES / 4);
        eraseCount++;
        erasesPerPage[page]++;
        return true;
    }
};

typedef FlashLog<SimFlash> Log;

static void fillContent(uint8_t content[TAG_CONTENT_BYTES], uint8_t tag) {
    for (size_t i = 0; i < TAG_CONTENT_BYTES; i++) content[i] = (uint8_t)(tag + i);
}

// Writes records at T0 + i for i in [first, first + n), each tagged with i in the first content byte.
static void writeSeries(Log& log, uint32_t n, uint32_t first = 0) {
    uint8_t c[TAG_CONTENT_BYTES];
    for (uint32_t i = first; i < first + n; i++) {
        fillContent(c, (uint8_t)i);
        ASSERT_TRUE(log.recordAdvert(T0 + i, c)) << "record " << i;
    }
}

TEST(FlashLog, StartsEmptyAndRejectsUntrustedClock) {
    SimFlash f(4);
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(0u, log.count());
    EXPECT_EQ(4 * LOG_SLOTS_PER_PAGE, log.capacity());
    uint8_t c[TAG_CONTENT_BYTES] = {0};
    EXPECT_FALSE(log.recordAdvert(CLOCK_FLOOR_UNIX - 1, c));
    EXPECT_EQ(0u, log.count());
    EXPECT_EQ(0, f.eraseCount);   // blank flash needs no erase

    SimFlash tiny(1);
    Log small(tiny);
    EXPECT_FALSE(small.begin());  // one page cannot hold a log and be erased as it wraps
    EXPECT_FALSE(small.recordAdvert(T0, c));
}

TEST(FlashLog, CapsPagesSoCursorsFitInSixteenBits) {
    SimFlash f(300);
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(LOG_MAX_PAGES, log.pages());
    EXPECT_EQ(TAG_LOG_MAX_RECORDS, log.capacity());
}

TEST(FlashLog, ReopenRecoversRecordsAndKeepsWriting) {
    SimFlash f(4);
    {
        Log log(f);
        ASSERT_TRUE(log.begin());
        writeSeries(log, 600);  // two full pages and part of a third
    }
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(600u, log.count());
    EXPECT_EQ(3u, log.pagesInUse());
    writeSeries(log, 1, 600);
    ASSERT_EQ(601u, log.count());
    for (uint32_t k = 0; k < log.count(); k++) {
        TagRecord r;
        ASSERT_TRUE(log.readRecord(k, r)) << k;
        ASSERT_EQ(T0 + k, r.time);
        ASSERT_EQ((uint8_t)k, r.content[0]);
    }
}

TEST(FlashLog, DropsOldestPageWhenFull) {
    SimFlash f(3);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 3 * LOG_SLOTS_PER_PAGE + 10);
    EXPECT_EQ(3u, log.pagesInUse());
    EXPECT_EQ(1u, log.pagesEvicted());
    EXPECT_EQ(1, f.eraseCount);  // the first three pages were blank
    EXPECT_EQ(2 * LOG_SLOTS_PER_PAGE + 10, log.count());

    TagRecord oldest{}, newest{};
    ASSERT_TRUE(log.oldestRecord(oldest));
    ASSERT_TRUE(log.newestRecord(newest));
    EXPECT_EQ(T0 + LOG_SLOTS_PER_PAGE, oldest.time);
    EXPECT_EQ(T0 + 3 * LOG_SLOTS_PER_PAGE + 9, newest.time);

    Log again(f);  // a reset keeps the same view
    ASSERT_TRUE(again.begin());
    EXPECT_EQ(log.count(), again.count());
    TagRecord o2{};
    ASSERT_TRUE(again.oldestRecord(o2));
    EXPECT_EQ(oldest.time, o2.time);
}

TEST(FlashLog, ErasesOncePerPageAndSpreadsWearEvenly) {
    SimFlash f(5);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 20 * LOG_SLOTS_PER_PAGE);  // 20 pages of records through a 5-page log
    EXPECT_EQ(15, f.eraseCount);                // one erase per page after the first five
    int lo = 99, hi = 0;
    for (int e : f.erasesPerPage) {
        lo = e < lo ? e : lo;
        hi = e > hi ? e : hi;
    }
    EXPECT_LE(hi - lo, 1);
}

TEST(FlashLog, PagesOnlyRequestedTimeRange) {
    SimFlash f(3);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 10);
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES];
    size_t n = log.readPage(T0 + 2, T0 + 5, 0, out, sizeof(out));
    ASSERT_EQ(PAGE_HEADER + 3 * TAG_RECORD_BYTES, n);
    EXPECT_EQ(3, out[3]);
    EXPECT_EQ(0, out[2] & 1);               // no more: range ended
    EXPECT_EQ(T0 + 2, wire::get32(out + PAGE_HEADER));
    EXPECT_EQ(T0 + 4, wire::get32(out + PAGE_HEADER + 2 * TAG_RECORD_BYTES));
}

TEST(FlashLog, PagesThroughSeveralFlashPagesWithCursor) {
    SimFlash f(3);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 600);
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES];
    uint32_t cursor = 0, total = 0, calls = 0, expectTime = T0;
    bool more = true;
    while (more) {
        size_t n = log.readPage(0, 0xFFFFFFFFu, cursor, out, sizeof(out));
        ASSERT_GT(n, 0u);
        for (int i = 0; i < out[3]; i++) {
            ASSERT_EQ(expectTime++, wire::get32(out + PAGE_HEADER + i * TAG_RECORD_BYTES));
        }
        total += out[3];
        cursor = wire::get16(out);
        more = out[2] & 1;
        calls++;
    }
    EXPECT_EQ(600u, total);
    EXPECT_EQ(60u, calls);  // 10 records per reply
}

TEST(FlashLog, CountsRangeAcrossPageBoundariesAndAfterEviction) {
    SimFlash f(3);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 3 * LOG_SLOTS_PER_PAGE + 20);  // page 0 is dropped
    uint32_t n = 0;
    ASSERT_TRUE(log.countRange(T0 + 250, T0 + 520, n));  // spans the boundary between two flash pages
    EXPECT_EQ(265u, n);   // T0 + 255 .. T0 + 519: earlier records were dropped with the oldest page
    ASSERT_TRUE(log.countRange(0, 0xFFFFFFFFu, n));
    EXPECT_EQ(log.count(), n);
}

TEST(FlashLog, SkipsTornSlotAndKeepsGoingAfterReset) {
    SimFlash f(3);
    {
        Log log(f);
        ASSERT_TRUE(log.begin());
        writeSeries(log, 5);
        uint8_t c[TAG_CONTENT_BYTES] = {1};
        f.tearNextProgramAt = 8;  // power fails halfway through a slot
        EXPECT_FALSE(log.recordAdvert(T0 + 5, c));
        writeSeries(log, 5, 6);   // later records still land in fresh slots
    }
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(11u, log.count());  // the damaged slot keeps its place
    TagRecord r;
    EXPECT_FALSE(log.readRecord(5, r));
    uint32_t n = 0;
    // The search steps over the damaged slot. A damaged slot exactly on a boundary has no readable
    // time, so it may be counted either side of it; away from the boundary the count is exact.
    ASSERT_TRUE(log.countRange(T0 + 7, T0 + 11, n));
    EXPECT_EQ(4u, n);

    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES];
    ASSERT_GT(log.readPage(0, 0xFFFFFFFFu, 0, out, sizeof(out)), 0u);
    EXPECT_EQ(10, out[3]);  // ten good records
}

TEST(FlashLog, RecoversWhenHeaderWriteFailsAfterErase) {
    SimFlash f(2);
    {
        Log log(f);
        ASSERT_TRUE(log.begin());
        writeSeries(log, 2 * LOG_SLOTS_PER_PAGE);  // both pages full
        uint8_t c[TAG_CONTENT_BYTES] = {0};
        f.failProgramsLeft = 1;                    // the new page is erased, then its header write fails
        EXPECT_FALSE(log.recordAdvert(T0 + 600, c));
        EXPECT_EQ(1u, log.writeFailures());
        EXPECT_EQ(1, f.eraseCount);
    }
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(LOG_SLOTS_PER_PAGE, log.count());  // the oldest page is gone, the newer one remains
    writeSeries(log, 1, 600);
    EXPECT_EQ(1, f.eraseCount);                  // the blank page is reused without another erase
    EXPECT_EQ(LOG_SLOTS_PER_PAGE + 1, log.count());
}

TEST(FlashLog, ErasesPagesLeftWithoutAValidHeader) {
    SimFlash f(3);
    memset(&f.data[1 * LOG_PAGE_BYTES], 0xA5, LOG_PAGE_BYTES);  // junk from an old firmware
    Log log(f);
    ASSERT_TRUE(log.begin());
    EXPECT_EQ(0u, log.count());
    writeSeries(log, LOG_SLOTS_PER_PAGE + 3);
    EXPECT_EQ(1, f.eraseCount);
    EXPECT_EQ(LOG_SLOTS_PER_PAGE + 3, log.count());
}

TEST(FlashLog, FailedEraseCanBeRetriedWithoutDroppingTwoPages) {
    SimFlash f(2);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 2 * LOG_SLOTS_PER_PAGE);
    uint8_t c[TAG_CONTENT_BYTES] = {0};
    f.failErasesLeft = 1;
    EXPECT_FALSE(log.recordAdvert(T0 + 600, c));
    ASSERT_TRUE(log.recordAdvert(T0 + 600, c));
    EXPECT_EQ(1u, log.pagesEvicted());
    EXPECT_EQ(LOG_SLOTS_PER_PAGE + 1, log.count());
}

TEST(FlashLog, EraseAllStartsAnEmptyLog) {
    SimFlash f(3);
    Log log(f);
    ASSERT_TRUE(log.begin());
    writeSeries(log, 300);
    ASSERT_TRUE(log.eraseAll());
    EXPECT_EQ(0u, log.count());
    Log again(f);
    ASSERT_TRUE(again.begin());
    EXPECT_EQ(0u, again.count());
    writeSeries(again, 3);
    EXPECT_EQ(3u, again.count());
}

TEST(PageEncoding, EncodePageRejectsSmallBuffer) {
    TagRecord page[2] = {{T0, {1}}, {T0 + 1, {2}}};
    uint8_t out[PAGE_HEADER + 2 * TAG_RECORD_BYTES];
    EXPECT_EQ(sizeof(out), encodePage(page, 2, 7, false, out, sizeof(out)));
    EXPECT_EQ(7, wire::get16(out));
    EXPECT_EQ(2, out[3]);
    EXPECT_EQ(0u, encodePage(page, 2, 7, false, out, sizeof(out) - 1));
}

TEST(TagRequest, ParsesAPageRequestLittleEndian) {
    uint8_t req[TAG_PAGE_REQUEST_LEN];
    req[0] = REQ_TYPE_GET_TAG_PAGE;
    wire::put32(req + 1, 1796119200UL);
    wire::put32(req + 5, 1796122800UL);
    wire::put16(req + 9, 7);
    TagPageRequest parsed{};
    ASSERT_TRUE(parseTagPageRequest(req, sizeof(req), parsed));
    EXPECT_EQ(1796119200UL, parsed.startTime);
    EXPECT_EQ(1796122800UL, parsed.endTime);
    EXPECT_EQ(7, parsed.cursor);
}

TEST(TagRequest, UsesACodeNoMeshCoreRequestUses) {
    // MeshCore's repeater, sensor and client requests occupy 0x00-0x09, including owner info (0x07).
    EXPECT_GT(REQ_TYPE_GET_TAG_PAGE, 0x09);
    const uint8_t ownerInfo[12] = {0x07, 0, 0, 0, 0, 0x9A, 0x31, 0xC7, 0x52};
    TagPageRequest parsed{};
    EXPECT_FALSE(parseTagPageRequest(ownerInfo, sizeof(ownerInfo), parsed));
}

TEST(TagRequest, AGatewayRequestPaddedToACipherBlockIsAccepted) {
    uint8_t req[12] = {};
    req[0] = REQ_TYPE_GET_TAG_PAGE;
    wire::put32(req + 1, T0);
    wire::put32(req + 5, T0 + 86400);
    wire::put16(req + 9, 3);
    TagPageRequest parsed{};
    ASSERT_TRUE(parseTagPageRequest(req, sizeof(req), parsed));
    EXPECT_EQ(T0, parsed.startTime);
    EXPECT_EQ(3, parsed.cursor);
}

TEST(TagRequest, RejectsTruncatedWrongTypeAndNull) {
    uint8_t req[TAG_PAGE_REQUEST_LEN] = {REQ_TYPE_GET_TAG_PAGE};
    TagPageRequest parsed{};
    EXPECT_FALSE(parseTagPageRequest(req, TAG_PAGE_REQUEST_LEN - 1, parsed));
    req[0] = 0x06;
    EXPECT_FALSE(parseTagPageRequest(req, sizeof(req), parsed));
    EXPECT_FALSE(parseTagPageRequest(nullptr, 0, parsed));
}

TEST(ScanWindowRequest, ParsesTheFieldsAndTimeAndIgnoresPadding) {
    uint8_t req[16] = {REQ_TYPE_SET_SCAN_WINDOW, (uint8_t)(int8_t)-5, 7, 20};
    wire::put32(req + 4, T0);
    ScanWindowRequest parsed{};
    ASSERT_TRUE(parseScanWindowRequest(req, sizeof(req), parsed));
    EXPECT_EQ(-5, parsed.tz);
    EXPECT_EQ(7, parsed.startHour);
    EXPECT_EQ(20, parsed.endHour);
    EXPECT_EQ(T0, parsed.unixTime);
    EXPECT_FALSE(parseScanWindowRequest(req, SCAN_WINDOW_REQUEST_LEN - 1, parsed));
    req[0] = REQ_TYPE_GET_TAG_PAGE;
    EXPECT_FALSE(parseScanWindowRequest(req, sizeof(req), parsed));
    EXPECT_FALSE(parseScanWindowRequest(nullptr, 0, parsed));
}

TEST(ScanWindowRequest, AppliesAValidWindowAndKeepsTheOwnersOnOffChoice) {
    BleSettings s;
    s.enabled = false;
    bool changed = false;
    ASSERT_TRUE(applyScanWindow(s, {10, 5, 21, 0}, changed));
    EXPECT_TRUE(changed);
    EXPECT_EQ(10, s.tzHours);
    EXPECT_EQ(5, s.startHour);
    EXPECT_EQ(21, s.endHour);
    EXPECT_FALSE(s.enabled);
    ASSERT_TRUE(applyScanWindow(s, {10, 5, 21, 0}, changed));
    EXPECT_FALSE(changed);   // the same window again is not saved again
}

TEST(ScanWindowRequest, RejectsAnInvalidWindowAndChangesNothing) {
    BleSettings s;
    bool changed = true;
    EXPECT_FALSE(applyScanWindow(s, {10, 21, 5, 0}, changed));    // start after end
    EXPECT_FALSE(applyScanWindow(s, {10, 5, 25, 0}, changed));    // end past midnight
    EXPECT_FALSE(applyScanWindow(s, {20, 5, 21, 0}, changed));    // timezone out of range
    EXPECT_EQ(0, s.tzHours);
    EXPECT_EQ(6, s.startHour);
    EXPECT_EQ(18, s.endHour);
}

TEST(ScanWindowRequest, AZeroWindowMeansNoneWasSentAndChangesNothing) {
    BleSettings s;
    s.tzHours = 10;
    bool changed = true;
    ASSERT_TRUE(applyScanWindow(s, {0, 0, 0, T0}, changed));
    EXPECT_FALSE(changed);
    EXPECT_EQ(10, s.tzHours);
    EXPECT_EQ(6, s.startHour);
    EXPECT_EQ(18, s.endHour);
}

TEST(Clock, TimesBeforeTheFloorAreNotTrustedIncludingBothBootSeeds) {
    EXPECT_FALSE(clockTrusted(1715770351UL));             // the RAK's boot seed, 2024-05-15
    EXPECT_FALSE(clockTrusted(1715770351UL + 86400UL * 365));   // a year of uptime on it
    EXPECT_FALSE(clockTrusted(1772323200UL));             // the ESP32's boot seed, 2026-03-01
    EXPECT_FALSE(clockTrusted(CLOCK_FLOOR_UNIX - 1));
    EXPECT_TRUE(clockTrusted(CLOCK_FLOOR_UNIX));
    EXPECT_TRUE(clockTrusted(T0));
}

TEST(Clock, NothingIsScannedUntilTheClockIsSet) {
    BleSettings s;
    s.startHour = 0;
    s.endHour = 24;
    EXPECT_FALSE(inScanWindow(s, 1715770351UL + 3600UL));   // a RAK just after a power cut
    EXPECT_STREQ("clock", scanReason(s, false, 1715770351UL + 3600UL));
    EXPECT_TRUE(inScanWindow(s, T0));
    s.enabled = false;
    EXPECT_STREQ("disabled", scanReason(s, false, 1715770351UL));   // the owner's choice is reported first
}

TEST(Clock, AnUnsetClockTakesAnyRealTimeAndASetOneOnlyASmallStepForward) {
    const uint32_t seed = 1715770351UL + 600;          // a RAK after a power cut
    EXPECT_TRUE(shouldSetClock(seed, T0));
    EXPECT_TRUE(shouldSetClock(seed, T0 + 365UL * 86400UL));
    EXPECT_FALSE(shouldSetClock(seed, 0));                   // no time sent
    EXPECT_FALSE(shouldSetClock(seed, seed + 100));          // not a real time
    // A clock that has been set only follows small forward corrections.
    EXPECT_TRUE(shouldSetClock(T0, T0 + 30));
    EXPECT_TRUE(shouldSetClock(T0, T0 + CLOCK_MAX_STEP_SECS));
    EXPECT_FALSE(shouldSetClock(T0, T0 + CLOCK_MAX_STEP_SECS + 1));
    EXPECT_FALSE(shouldSetClock(T0, T0));                    // never backwards or sideways
    EXPECT_FALSE(shouldSetClock(T0 + 100, T0));
}

TEST(TagRequest, OnlyReadOnlyClientsAndAboveMayReadTags) {
    EXPECT_FALSE(canReadTags(0));   // guest
    EXPECT_TRUE(canReadTags(1));    // read-only
    EXPECT_TRUE(canReadTags(2));    // read-write
    EXPECT_TRUE(canReadTags(3));    // admin
}

TEST(TagRequest, AFullPageReplyFitsTheEncryptedLimit) {
    // Worst case: header plus a full page of records, behind the 4-byte reflected timestamp.
    TagRecord page[TAG_PAGE_RECORDS];
    for (uint8_t i = 0; i < TAG_PAGE_RECORDS; i++) page[i] = TagRecord{T0 + i, {i}};
    uint8_t out[184];
    size_t n = encodePage(page, TAG_PAGE_RECORDS, 10, true, out, sizeof(out));
    EXPECT_EQ(PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES, n);
    EXPECT_LE(4 + n, 167u);   // Mesh::createDatagram refuses more than 167 plaintext bytes
}

TEST(BleWindow, UsesLocalHoursWithOffset) {
    BleSettings s;
    s.startHour = 6;
    s.endHour = 20;
    s.tzHours = 10;
    // 2026-12-01 00:00 UTC is 10:00 local: inside.
    EXPECT_TRUE(inScanWindow(s, 1796083200UL));
    // 2026-12-01 12:00 UTC is 22:00 local: outside.
    EXPECT_FALSE(inScanWindow(s, 1796126400UL));
}

TEST(BleWindow, ScanReasonExplainsScannerState) {
    BleSettings s;
    s.startHour = 6;
    s.endHour = 18;
    s.tzHours = 0;
    const uint32_t noon = 1796126400UL;   // 2026-12-01 12:00 UTC
    const uint32_t night = 1796083200UL + 18 * 3600UL;  // 2026-12-01 18:00 UTC, window ends
    EXPECT_STREQ("scanning", scanReason(s, true, noon));
    EXPECT_STREQ("stopped", scanReason(s, false, noon));
    EXPECT_STREQ("window", scanReason(s, false, night));
    s.enabled = false;
    EXPECT_STREQ("disabled", scanReason(s, false, noon));
}

TEST(BleCommand, SetsValidHoursAndRejectsBadOnes) {
    BleSettings s;
    char reply[64];
    EXPECT_TRUE(applyBleCommand(s, "hours 7 19", reply, sizeof(reply)));
    EXPECT_STREQ("OK", reply);
    EXPECT_EQ(7, s.startHour);

    EXPECT_TRUE(applyBleCommand(s, "hours 19 7", reply, sizeof(reply)));
    EXPECT_EQ(7, s.startHour);
    EXPECT_STREQ("ERR start must be before end", reply);
}

TEST(BleCommand, DurationCannotExceedInterval) {
    BleSettings s;
    char reply[64];
    applyBleCommand(s, "duration 200", reply, sizeof(reply));
    EXPECT_STREQ("ERR duration must be 3 ms to interval", reply);
    EXPECT_EQ(50, s.durationMs);
}

TEST(BleCommand, ReturnsFalseForUnknownSubcommand) {
    BleSettings s;
    char reply[64];
    EXPECT_FALSE(applyBleCommand(s, "bogus 1", reply, sizeof(reply)));
}

TEST(BleSettingsImage, RoundTripsAllFields) {
    BleSettings s;
    s.enabled = false;
    s.startHour = 7;
    s.endHour = 19;
    s.tzHours = -5;
    s.intervalMs = 2000;
    s.durationMs = 300;
    uint8_t img[BLE_SETTINGS_BYTES];
    ASSERT_EQ(BLE_SETTINGS_BYTES, serializeBleSettings(s, img));
    BleSettings out;
    ASSERT_TRUE(deserializeBleSettings(img, sizeof(img), out));
    EXPECT_FALSE(out.enabled);
    EXPECT_EQ(7, out.startHour);
    EXPECT_EQ(19, out.endHour);
    EXPECT_EQ(-5, out.tzHours);
    EXPECT_EQ(2000, out.intervalMs);
    EXPECT_EQ(300, out.durationMs);
}

TEST(BleSettingsImage, RejectsInvalidImageAndKeepsCurrent) {
    BleSettings s;
    uint8_t img[BLE_SETTINGS_BYTES];
    serializeBleSettings(s, img);
    img[2] = 20;  // start 20 >= end 18
    BleSettings out;
    out.startHour = 1;
    EXPECT_FALSE(deserializeBleSettings(img, sizeof(img), out));
    EXPECT_EQ(1, out.startHour);
    EXPECT_FALSE(deserializeBleSettings(img, sizeof(img) - 1, out));
}

// Builds a manufacturer-data advert: length, 0xFF, company ID (LE), then 11 content bytes.
static void buildTagAdvert(uint8_t out[4 + TAG_CONTENT_BYTES], uint16_t company) {
    out[0] = 3 + TAG_CONTENT_BYTES;
    out[1] = 0xFF;
    out[2] = (uint8_t)company;
    out[3] = (uint8_t)(company >> 8);
    for (size_t i = 0; i < TAG_CONTENT_BYTES; i++) out[4 + i] = (uint8_t)(0xA0 + i);
}

TEST(TagScanner, ExtractsContentForCustomCompanyId) {
    uint8_t adv[4 + TAG_CONTENT_BYTES];
    buildTagAdvert(adv, TAG_CUSTOM_COMPANY_ID);
    uint8_t content[TAG_CONTENT_BYTES] = {0};
    ASSERT_TRUE(tagAdvertContent(adv, sizeof(adv), content));
    EXPECT_EQ(0xA0, content[0]);
    EXPECT_EQ(0xAA, content[TAG_CONTENT_BYTES - 1]);
}

TEST(TagScanner, RejectsAppleAdvert) {
    uint8_t adv[4 + TAG_CONTENT_BYTES];
    buildTagAdvert(adv, 0x004C);
    uint8_t content[TAG_CONTENT_BYTES];
    EXPECT_FALSE(tagAdvertContent(adv, sizeof(adv), content));
}

TEST(TagScanner, FindsManufacturerDataAfterOtherAdStructures) {
    uint8_t tag[4 + TAG_CONTENT_BYTES];
    buildTagAdvert(tag, TAG_CUSTOM_COMPANY_ID);
    uint8_t adv[3 + sizeof(tag)] = {0x02, 0x01, 0x06};
    memcpy(adv + 3, tag, sizeof(tag));
    uint8_t content[TAG_CONTENT_BYTES] = {0};
    EXPECT_TRUE(tagAdvertContent(adv, sizeof(adv), content));
    EXPECT_EQ(0xA0, content[0]);
}

TEST(TagScanner, RejectsWrongLengthAndTruncatedField) {
    uint8_t adv[4 + TAG_CONTENT_BYTES];
    buildTagAdvert(adv, TAG_CUSTOM_COMPANY_ID);
    uint8_t content[TAG_CONTENT_BYTES];
    adv[0] = 0x0A;  // content length 7, not 11
    EXPECT_FALSE(tagAdvertContent(adv, sizeof(adv), content));
    buildTagAdvert(adv, TAG_CUSTOM_COMPANY_ID);
    EXPECT_FALSE(tagAdvertContent(adv, sizeof(adv) - 1, content));  // field runs past the end
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
