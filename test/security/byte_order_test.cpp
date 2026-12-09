#include "../../util/byte_order.h"

#include <array>
#include <gtest/gtest.h>

TEST(byte_order, round_trips_u16) {
    std::array<uint8_t, 2> bytes{};

    write_be_u16(
        bytes.data(),
        0x1234);

    EXPECT_EQ(
        read_be_u16(bytes.data()),
        0x1234);
}

TEST(byte_order, round_trips_u32) {
    std::array<uint8_t, 4> bytes{};

    write_be_u32(bytes.data(), 0x12345678);

    EXPECT_EQ(
        read_be_u32(bytes.data()),
        0x12345678u);
}

TEST(byte_order, round_trips_u64) {
    std::array<uint8_t, 8> bytes{};

    write_be_u64(
        bytes.data(),
        0x0123456789abcdefULL);

    EXPECT_EQ(
        read_be_u64(bytes.data()),
        0x0123456789abcdefULL);
}
