#pragma once

#include <cstddef>
#include <cstdint>

inline uint16_t read_be_u16(const uint8_t *input) {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(input[0]) << 8) |
        static_cast<uint16_t>(input[1]));
}

inline uint32_t read_be_u32(const uint8_t *input) {
    return
        (static_cast<uint32_t>(input[0]) << 24) |
        (static_cast<uint32_t>(input[1]) << 16) |
        (static_cast<uint32_t>(input[2]) << 8) |
        static_cast<uint32_t>(input[3]);
}

inline uint64_t read_be_u64(const uint8_t *input) {
    uint64_t value = 0;

    for (size_t index = 0; index < sizeof(uint64_t); ++index) {
        value = (value << 8) | input[index];
    }

    return value;
}

inline void write_be_u16(uint8_t *output, uint16_t value) {
    output[0] = static_cast<uint8_t>((value >> 8) & 0xff);
    output[1] = static_cast<uint8_t>(value & 0xff);
}

inline void write_be_u32(uint8_t *output, uint32_t value) {
    output[0] = static_cast<uint8_t>((value >> 24) & 0xff);
    output[1] = static_cast<uint8_t>((value >> 16) & 0xff);
    output[2] = static_cast<uint8_t>((value >> 8) & 0xff);
    output[3] = static_cast<uint8_t>(value & 0xff);
}

inline void write_be_u64(uint8_t *output, uint64_t value) {
    for (int index = 7; index >= 0; --index) {
        output[index] = static_cast<uint8_t>(value & 0xff);
        value >>= 8;
    }
}
