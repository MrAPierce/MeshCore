#include <gtest/gtest.h>
#include "../../examples/sensor_node/TagLog.h"
#include "../../examples/sensor_node/BleSettings.h"

using namespace sensor_node;

static const uint8_t MAC_A[6] = {1, 2, 3, 4, 5, 6};
static const uint8_t MAC_B[6] = {9, 8, 7, 6, 5, 4};
// 2024-06-01 10:00:00 UTC, comfortably above the clock floor.
static const uint32_t T0 = 1717236000UL;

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

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
