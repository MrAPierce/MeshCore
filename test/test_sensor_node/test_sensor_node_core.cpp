#include <gtest/gtest.h>
#include "../../examples/sensor_node/TagLog.h"
#include "../../examples/sensor_node/DayStore.h"
#include "../../examples/sensor_node/BleSettings.h"
#include "../../examples/sensor_node/TagScanner.h"

using namespace sensor_node;

static const uint8_t MAC_A[6] = {1, 2, 3, 4, 5, 6};
static const uint8_t MAC_B[6] = {9, 8, 7, 6, 5, 4};
// 2024-06-01 10:00:00 UTC, comfortably above the clock floor.
static const uint32_t T0 = 1717236000UL;

TEST(HourlySeries, StartsAtCurrentHourWhenLogIsEmpty) {
    EXPECT_EQ(500u, hourlySeriesStart(500, 0, false, 336));
}

TEST(HourlySeries, StartsAtOldestRetainedHourWithinWindow) {
    EXPECT_EQ(480u, hourlySeriesStart(500, 480, true, 336));
}

TEST(HourlySeries, ClampsStartToSeriesWindow) {
    // Oldest record is hour 100, but the window only reaches back 1000 or 336 hours from hour 1164.
    EXPECT_EQ(164u, hourlySeriesStart(1164, 100, true, 1000));
    EXPECT_EQ(828u, hourlySeriesStart(1164, 100, true, 336));
}

TEST(TagLog, RejectsRecordsBelowClockFloor) {
    TagLog<8> log;
    EXPECT_FALSE(log.recordAdvert(CLOCK_FLOOR_UNIX - 1, MAC_A));
    EXPECT_EQ(0, log.size());
}

TEST(TagLog, CountsPerTagPerHour) {
    TagLog<8> log;
    log.recordAdvert(T0, MAC_A);
    log.recordAdvert(T0 + 60, MAC_A);
    log.recordAdvert(T0 + 120, MAC_B);
    log.recordAdvert(T0 + 3600, MAC_A);
    EXPECT_EQ(3, log.size());
    EXPECT_EQ(3u, log.hourTotal(T0 / 3600));
    EXPECT_EQ(1u, log.hourTotal(T0 / 3600 + 1));
}

TEST(TagLog, EvictsOldestDayWhenFull) {
    TagLog<4> log;
    uint32_t dayStart = T0 - (T0 % 86400);
    log.recordAdvert(dayStart + 3600, MAC_A);         // day 1
    log.recordAdvert(dayStart + 7200, MAC_B);         // day 1
    log.recordAdvert(dayStart + 86400 + 3600, MAC_A); // day 2
    log.recordAdvert(dayStart + 86400 + 7200, MAC_B); // day 2
    EXPECT_TRUE(log.recordAdvert(dayStart + 2 * 86400, MAC_A));  // day 3 forces eviction
    EXPECT_EQ(1u, log.evictedDays());
    EXPECT_EQ(2u, log.evictedEntries());
    EXPECT_EQ(dayStart / 86400 + 1, log.oldestDay());
}

TEST(TagLog, PagesOnlyRequestedHourRange) {
    TagLog<32> log;
    uint8_t mac[6];
    for (int i = 0; i < 25; i++) {
        mac[0] = (uint8_t)i;
        log.recordAdvert(T0 + i * 3600, mac);
    }
    uint32_t first = T0 / 3600;
    TagEntry page[TAG_PAGE_RECORDS];
    uint16_t next = 0;
    uint8_t got = log.readPage(first, first + 5, 0, page, TAG_PAGE_RECORDS, next);
    EXPECT_EQ(5, got);
    EXPECT_EQ(first, page[0].hour);
    EXPECT_EQ(first + 4, page[4].hour);
    EXPECT_FALSE(log.hasMore(next));
}

TEST(TagLog, PagesThroughFullLogWithCursor) {
    TagLog<64> log;
    uint8_t mac[6] = {0};
    for (int i = 0; i < 30; i++) {
        mac[0] = (uint8_t)i;
        log.recordAdvert(T0, mac);
    }
    uint32_t hour = T0 / 3600;
    TagEntry page[TAG_PAGE_RECORDS];
    uint16_t cursor = 0;
    int total = 0;
    while (log.hasMore(cursor)) {
        uint16_t next = 0;
        total += log.readPage(hour, hour + 1, cursor, page, TAG_PAGE_RECORDS, next);
        cursor = next;
    }
    EXPECT_EQ(30, total);
}

TEST(BleWindow, UsesLocalHoursWithOffset) {
    BleSettings s;
    s.startHour = 6;
    s.endHour = 20;
    s.tzHours = 10;
    // 2024-06-01 00:00 UTC is 10:00 local: inside.
    EXPECT_TRUE(inScanWindow(s, 1717200000UL));
    // 2024-06-01 12:00 UTC is 22:00 local: outside.
    EXPECT_FALSE(inScanWindow(s, 1717243200UL));
}

TEST(BleWindow, ScanReasonExplainsScannerState) {
    BleSettings s;
    s.startHour = 6;
    s.endHour = 18;
    s.tzHours = 0;
    const uint32_t noon = 1717243200UL;   // 2024-06-01 12:00 UTC
    const uint32_t night = 1717200000UL + 18 * 3600UL;  // 2024-06-01 18:00 UTC, window ends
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

TEST(TagLogImage, RoundTripsEntriesAndEvictionCounters) {
    TagLog<8> src;
    src.recordAdvert(T0, MAC_A);
    src.recordAdvert(T0 + 60, MAC_A);
    src.recordAdvert(T0 + 120, MAC_B);
    uint8_t img[TagLog<8>::MAX_IMAGE_BYTES];
    size_t n = src.serialize(img, sizeof(img));
    ASSERT_EQ(TAG_IMAGE_HEADER + 2 * TAG_IMAGE_ENTRY, n);

    TagLog<8> dst;
    ASSERT_TRUE(dst.deserialize(img, n));
    EXPECT_EQ(2, dst.size());
    EXPECT_EQ(3u, dst.hourTotal(T0 / 3600));
}

TEST(TagLogImage, RejectsCorruptImageAndLeavesLogUnchanged) {
    TagLog<8> log;
    log.recordAdvert(T0, MAC_A);
    uint8_t img[TagLog<8>::MAX_IMAGE_BYTES];
    size_t n = log.serialize(img, sizeof(img));

    TagLog<8> dst;
    dst.recordAdvert(T0, MAC_B);
    img[0] = 'X';
    EXPECT_FALSE(dst.deserialize(img, n));
    img[0] = 'T';
    EXPECT_FALSE(dst.deserialize(img, n - 1));
    EXPECT_EQ(1, dst.size());
    EXPECT_EQ(1u, dst.hourTotal(T0 / 3600));
}

TEST(TagLogPage, EncodesHeaderAndRecordsWithMoreFlag) {
    TagLog<64> log;
    uint8_t mac[6] = {0};
    for (int i = 0; i < 25; i++) {
        mac[0] = (uint8_t)i;
        log.recordAdvert(T0, mac);
    }
    uint32_t hour = T0 / 3600;
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * PAGE_ENTRY];
    size_t n = log.writePage(hour, hour + 1, 0, out, sizeof(out));
    ASSERT_EQ(PAGE_HEADER + TAG_PAGE_RECORDS * PAGE_ENTRY, n);
    EXPECT_EQ(TAG_PAGE_RECORDS, out[3]);          // count
    EXPECT_EQ(1, out[2]);                         // more: 6 records remain
    EXPECT_EQ(TAG_PAGE_RECORDS, out[0] | (out[1] << 8));  // nextCursor
    EXPECT_EQ(0, out[PAGE_HEADER]);               // first record MAC[0]
    EXPECT_EQ(1, out[PAGE_HEADER + 6]);           // first record count (LE u16)
    EXPECT_EQ(0, out[PAGE_HEADER + 7]);

    EXPECT_EQ(0u, log.writePage(hour, hour + 1, 0, out, PAGE_HEADER + 1));  // too small
}

TEST(TagLogPage, WalksWholeLogAcrossPagesAndHonoursHourWindow) {
    TagLog<128> log;
    uint8_t mac[6] = {0};
    for (int i = 0; i < 45; i++) {
        mac[0] = (uint8_t)i;
        log.recordAdvert(T0, mac);
    }
    log.recordAdvert(T0 + 3600, MAC_B);  // other hour, must be skipped
    uint32_t hour = T0 / 3600;
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * PAGE_ENTRY];
    uint16_t cursor = 0;
    int pages = 0, total = 0;
    bool more = true;
    while (more) {
        size_t n = log.writePage(hour, hour + 1, cursor, out, sizeof(out));
        ASSERT_GT(n, 0u);
        total += out[3];
        cursor = out[0] | (out[1] << 8);
        more = out[2] & 1;
        pages++;
    }
    EXPECT_EQ(45, total);
    EXPECT_EQ(3, pages);  // 19 + 19 + 7 matches; the other-hour record is scanned but not returned
}

TEST(TagScanner, MatchesCustomCompanyId) {
    const uint8_t adv[] = {0x03, 0xFF, 0xFF, 0xFF};
    EXPECT_TRUE(isTagAdvert(adv, sizeof(adv)));
}

TEST(TagScanner, RejectsAppleAdvert) {
    const uint8_t apple[] = {0x05, 0xFF, 0x4C, 0x00, 0x12, 0x19};
    EXPECT_FALSE(isTagAdvert(apple, sizeof(apple)));
}

TEST(TagScanner, FindsManufacturerDataAfterOtherAdStructures) {
    const uint8_t adv[] = {0x02, 0x01, 0x06, 0x03, 0xFF, 0xFF, 0xFF};
    EXPECT_TRUE(isTagAdvert(adv, sizeof(adv)));
}

TEST(TagScanner, RejectsTruncatedFieldAndOtherCompanies) {
    const uint8_t otherCompany[] = {0x03, 0xFF, 0x06, 0x00};
    const uint8_t truncated[] = {0x09, 0xFF, 0xFF, 0xFF};
    EXPECT_FALSE(isTagAdvert(otherCompany, sizeof(otherCompany)));
    EXPECT_FALSE(isTagAdvert(truncated, sizeof(truncated)));
}

TEST(TagLog, RefusesSameDayRecordWhenFullInsteadOfWiping) {
    TagLog<2> log;
    uint32_t dayStart = T0 - (T0 % 86400);
    EXPECT_TRUE(log.recordAdvert(dayStart + 3600, MAC_A));
    EXPECT_TRUE(log.recordAdvert(dayStart + 7200, MAC_B));
    EXPECT_FALSE(log.recordAdvert(dayStart + 10800, MAC_A));
    EXPECT_EQ(2, log.size());
    EXPECT_EQ(0u, log.evictedDays());
    EXPECT_EQ(1u, log.hourTotal(dayStart / 3600 + 1));
}

TEST(DayIndex, DropsOldestDayWhenFourteenAreHeld) {
    DayIndex idx;
    uint32_t dropped = 0;
    for (uint32_t d = 100; d < 114; d++) EXPECT_FALSE(idx.addDay(d, dropped));
    EXPECT_EQ(14, idx.n);
    EXPECT_TRUE(idx.addDay(114, dropped));
    EXPECT_EQ(100u, dropped);
    EXPECT_EQ(101u, idx.oldestDay());
    EXPECT_EQ(1u, idx.evictedDays);
    EXPECT_FALSE(idx.contains(100));
    EXPECT_TRUE(idx.contains(114));
}

TEST(DayIndex, RefusesOlderThanAllRetainedDayWhenFull) {
    DayIndex idx;
    uint32_t dropped = 0;
    for (uint32_t d = 100; d < 114; d++) idx.addDay(d, dropped);
    EXPECT_TRUE(idx.addDay(50, dropped));
    EXPECT_EQ(50u, dropped);
    EXPECT_FALSE(idx.contains(50));
    EXPECT_EQ(100u, idx.oldestDay());
}

TEST(DayIndexImage, RoundTripsAndRejectsUnorderedDays) {
    DayIndex src;
    uint32_t dropped = 0;
    src.addDay(20, dropped);
    src.addDay(18, dropped);
    uint8_t img[DayIndex::MAX_IMAGE_BYTES];
    size_t n = src.serialize(img, sizeof(img));
    ASSERT_EQ(DAY_INDEX_HEADER + 2 * 4, n);

    DayIndex dst;
    ASSERT_TRUE(dst.deserialize(img, n));
    EXPECT_EQ(2, dst.n);
    EXPECT_EQ(18u, dst.oldestDay());
    EXPECT_TRUE(dst.contains(20));

    img[DAY_INDEX_HEADER] = 21;  // first day now 21 > second day 20
    EXPECT_FALSE(dst.deserialize(img, n));
    EXPECT_EQ(18u, dst.oldestDay());
    EXPECT_FALSE(dst.deserialize(img, n - 1));
}

TEST(DayPage, WalksAcrossDayFilesWithGlobalCursor) {
    TagLog<8> a, b, c;
    uint8_t mac[6] = {0};
    mac[0] = 1; a.recordAdvert(T0, mac);
    mac[0] = 2; a.recordAdvert(T0, mac);
    mac[0] = 3; c.recordAdvert(T0 + 86400, mac);
    TagLog<8>* logs[3] = {&a, &b, &c};
    auto source = [&](uint8_t i) { return logs[i]; };

    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * PAGE_ENTRY];
    uint16_t cursor = 0;
    int total = 0, requests = 0;
    bool more = true;
    while (more && requests < 10) {
        size_t n = writeDayPage<8>(3, source, 0, 0xFFFFFFFFu, cursor, out, sizeof(out));
        ASSERT_GT(n, 0u);
        total += out[3];
        cursor = out[0] | (out[1] << 8);
        more = out[2] & 1;
        requests++;
    }
    EXPECT_FALSE(more);
    EXPECT_EQ(3, total);
    EXPECT_GE(requests, 2);
}

TEST(DayPage, SkipsMissingDayFilesAndReportsNoMoreAtEnd) {
    TagLog<8> only;
    uint8_t mac[6] = {7};
    only.recordAdvert(T0, mac);
    TagLog<8>* logs[2] = {nullptr, &only};
    auto source = [&](uint8_t i) { return logs[i]; };
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * PAGE_ENTRY];
    size_t n = writeDayPage<8>(2, source, 0, 0xFFFFFFFFu, 0, out, sizeof(out));
    ASSERT_GT(n, 0u);
    EXPECT_EQ(1, out[3]);
    EXPECT_EQ(0, out[2] & 1);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
