#pragma once

#include "encrypted_log.h"

#include <cstddef>
#include <cstdint>

constexpr uint16_t COMPACT_RECORD_MAGIC = 0x4552;

constexpr size_t COMPACT_RECORD_HEADER_BYTES =
    sizeof(uint16_t) +
    sizeof(uint8_t) +
    sizeof(uint8_t) +
    sizeof(uint64_t) +
    sizeof(uint32_t) +
    sizeof(uint8_t) +
    NONCE_BYTES +
    sizeof(uint16_t);

constexpr size_t MAX_COMPACT_RECORD_BYTES =
    COMPACT_RECORD_HEADER_BYTES +
    MAX_PAYLOAD_BYTES +
    TAG_BYTES;

bool serialize_compact_record(
    const encrypted_log_record &record,
    uint8_t *output,
    size_t output_capacity,
    size_t &output_length);

bool deserialize_compact_record(
    const uint8_t *input,
    size_t input_length,
    encrypted_log_record &record);
