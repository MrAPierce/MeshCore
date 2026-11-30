#include <gtest/gtest.h>
#include <vector>
#include "../../examples/sensor_node/TagRing.h"
#include "../../examples/sensor_node/BleSettings.h"
#include "../../examples/sensor_node/TagScanner.h"

using namespace sensor_node;

// 2024-06-01 10:00:00 UTC, comfortably above the clock floor.
static const uint32_t T0 = 1717236000UL;

// In-memory slot store. Slot s occupies bytes [s*TAG_RECORD_BYTES, (s+1)*TAG_RECORD_BYTES).
struct MemIo {
    std::vector<uint8_t> data;
    bool failWrites = false;
    explicit MemIo(uint32_t slots) : data(slots * TAG_RECORD_BYTES, 0) {}
    bool readSlot(uint32_t slot, uint8_t* out) {
        memcpy(out, &data[slot * TAG_RECORD_BYTES], TAG_RECORD_BYTES);
        return true;
    }
    bool writeSlot(uint32_t slot, const uint8_t* in) {
        if (failWrites) return false;
        memcpy(&data[slot * TAG_RECORD_BYTES], in, TAG_RECORD_BYTES);
        return true;
    }
};

static void fillContent(uint8_t content[TAG_CONTENT_BYTES], uint8_t tag) {
    for (size_t i = 0; i < TAG_CONTENT_BYTES; i++) content[i] = (uint8_t)(tag + i);
}

// Writes records at T0 + i for i in [0, n), each tagged with its index in the first content byte.
static void writeSeries(TagRing<MemIo>& ring, uint32_t n) {
    uint8_t c[TAG_CONTENT_BYTES];
    for (uint32_t i = 0; i < n; i++) {
        fillContent(c, (uint8_t)i);
        ASSERT_TRUE(ring.recordAdvert(T0 + i, c));
    }
}

TEST(HourlySeries, StartsAtCurrentHourWhenRingIsEmpty) {
    EXPECT_EQ(500u, hourlySeriesStart(500, false, 0, 336));
}

TEST(HourlySeries, StartsAtOldestHeldHourWithinWindow) {
    EXPECT_EQ(480u, hourlySeriesStart(500, true, 480, 336));
}

TEST(HourlySeries, ClampsStartToSeriesWindow) {
    // Window of 1000 hours ending at hour 1164 starts at 165; of 336 hours starts at 829.
    EXPECT_EQ(165u, hourlySeriesStart(1164, true, 100, 1000));
    EXPECT_EQ(829u, hourlySeriesStart(1164, true, 100, 336));
}

TEST(TagRing, RejectsRecordsBelowClockFloorAndZeroCapacity) {
    MemIo io(4);
    TagRing<MemIo> ring(io);
    uint8_t c[TAG_CONTENT_BYTES] = {0};
    ring.setIndex(TagRingIndex{4, 0, 0, 0});
    EXPECT_FALSE(ring.recordAdvert(CLOCK_FLOOR_UNIX - 1, c));
    EXPECT_EQ(0u, ring.index().count);

    TagRing<MemIo> unsized(io);
    EXPECT_FALSE(unsized.recordAdvert(T0, c));
}

TEST(TagRing, FillsThenOverwritesOldestAtHead) {
    MemIo io(3);
    TagRing<MemIo> ring(io);
    ring.setIndex(TagRingIndex{3, 0, 0, 0});
    writeSeries(ring, 5);  // records 0..4; 0 and 1 are overwritten
    EXPECT_EQ(3u, ring.index().count);
    EXPECT_EQ(2u, ring.index().overwritten);

    TagRecord oldest{}, newest{};
    ASSERT_TRUE(ring.oldestRecord(oldest));
    ASSERT_TRUE(ring.newestRecord(newest));
    EXPECT_EQ(T0 + 2, oldest.time);
    EXPECT_EQ(T0 + 4, newest.time);
    EXPECT_EQ(2, oldest.content[0]);
}

TEST(TagRing, FailedSlotWriteLeavesIndexUnchanged) {
    MemIo io(3);
    TagRing<MemIo> ring(io);
    ring.setIndex(TagRingIndex{3, 0, 0, 0});
    uint8_t c[TAG_CONTENT_BYTES] = {0};
    io.failWrites = true;
    EXPECT_FALSE(ring.recordAdvert(T0, c));
    EXPECT_EQ(0u, ring.index().count);
    EXPECT_EQ(0u, ring.index().head);
}

TEST(TagRing, PagesOnlyRequestedTimeRange) {
    MemIo io(32);
    TagRing<MemIo> ring(io);
    ring.setIndex(TagRingIndex{32, 0, 0, 0});
    writeSeries(ring, 10);
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES];
    size_t n = ring.readPage(T0 + 2, T0 + 5, 0, out, sizeof(out));
    ASSERT_EQ(PAGE_HEADER + 3 * TAG_RECORD_BYTES, n);
    EXPECT_EQ(3, out[3]);
    EXPECT_EQ(0, out[2] & 1);               // no more: range ended
    EXPECT_EQ(T0 + 2, wire::get32(out + PAGE_HEADER));
    EXPECT_EQ(T0 + 4, wire::get32(out + PAGE_HEADER + 2 * TAG_RECORD_BYTES));
}

TEST(TagRing, PagesThroughWrappedRingWithCursor) {
    // 29 writes into 24 slots: the ring holds records 5..28, with head wrapped to slot 5.
    MemIo io(24);
    TagRing<MemIo> ring(io);
    ring.setIndex(TagRingIndex{24, 0, 0, 0});
    writeSeries(ring, 29);
    EXPECT_EQ(5u, ring.index().overwritten);
    uint8_t out[PAGE_HEADER + TAG_PAGE_RECORDS * TAG_RECORD_BYTES];
    uint32_t cursor = 0;
    int pages = 0, total = 0;
    bool more = true;
    uint32_t firstTag = 0xFFFFFFFFu;
    while (more) {
        size_t n = ring.readPage(0, 0xFFFFFFFFu, cursor, out, sizeof(out));
        ASSERT_GT(n, 0u);
        if (firstTag == 0xFFFFFFFFu) firstTag = out[PAGE_HEADER + 4];
        total += out[3];
        cursor = wire::get16(out);
        more = out[2] & 1;
        pages++;
    }
    EXPECT_EQ(24, total);
    EXPECT_EQ(3, pages);  // 10 + 10 + 4
    EXPECT_EQ(5u, firstTag);  // oldest surviving record is the 6th written
}

TEST(TagRing, CountsRangeAcrossWrap) {
    MemIo io(20);
    TagRing<MemIo> ring(io);
    ring.setIndex(TagRingIndex{20, 0, 0, 0});
    writeSeries(ring, 25);
    uint32_t n = 0;
    ASSERT_TRUE(ring.countRange(T0 + 10, T0 + 20, n));
    EXPECT_EQ(10u, n);
    ASSERT_TRUE(ring.countRange(0, 0xFFFFFFFFu, n));
    EXPECT_EQ(20u, n);
    ASSERT_TRUE(ring.countRange(T0, T0 + 10, n));  // overwritten records 0..4 are gone
    EXPECT_EQ(5u, n);
}

TEST(TagRing, EncodePageRejectsSmallBuffer) {
    TagRecord page[2] = {{T0, {1}}, {T0 + 1, {2}}};
    uint8_t out[PAGE_HEADER + 2 * TAG_RECORD_BYTES];
    EXPECT_EQ(sizeof(out), encodePage(page, 2, 7, false, out, sizeof(out)));
    EXPECT_EQ(7, wire::get16(out));
    EXPECT_EQ(2, out[3]);
    EXPECT_EQ(0u, encodePage(page, 2, 7, false, out, sizeof(out) - 1));
}

TEST(TagRingIndex, RoundTripsAndRejectsCorruptImage) {
    TagRingIndex src{20, 7, 15, 3};
    uint8_t img[TagRingIndex::BYTES];
    ASSERT_EQ(TagRingIndex::BYTES, src.serialize(img, sizeof(img)));

    TagRingIndex dst;
    ASSERT_TRUE(dst.deserialize(img, sizeof(img)));
    EXPECT_EQ(20u, dst.capacity);
    EXPECT_EQ(7u, dst.head);
    EXPECT_EQ(15u, dst.count);
    EXPECT_EQ(3u, dst.overwritten);

    img[0] = 'X';
    EXPECT_FALSE(dst.deserialize(img, sizeof(img)));
    img[0] = 'T';
    EXPECT_FALSE(dst.deserialize(img, sizeof(img) - 1));
    TagRingIndex badHead{20, 20, 0, 0};
    ASSERT_EQ(TagRingIndex::BYTES, badHead.serialize(img, sizeof(img)));
    EXPECT_FALSE(dst.deserialize(img, sizeof(img)));
    EXPECT_EQ(7u, dst.head);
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
