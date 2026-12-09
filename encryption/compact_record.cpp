#include "compact_record.h"

#include "../util/byte_order.h"

#include <cstring>

bool serialize_compact_record(
    const encrypted_log_record &record,
    uint8_t *output,
    size_t output_capacity,
    size_t &output_length) {

    output_length = 0;

    if (output == nullptr ||
        record.format_version != FORMAT_VERSION ||
        record.ciphertext_length > MAX_PAYLOAD_BYTES) {
        return false;
    }

    const size_t required =
        COMPACT_RECORD_HEADER_BYTES +
        record.ciphertext_length +
        TAG_BYTES;

    if (output_capacity < required) {
        return false;
    }

    size_t offset = 0;

    write_be_u16(
        output + offset,
        COMPACT_RECORD_MAGIC);
    offset += sizeof(uint16_t);

    output[offset++] = record.format_version;
    output[offset++] = record.key_generation;

    write_be_u64(
        output + offset,
        record.sequence);
    offset += sizeof(uint64_t);

    write_be_u32(
        output + offset,
        record.timestamp_ms);
    offset += sizeof(uint32_t);

    output[offset++] = record.record_type;

    memcpy(
        output + offset,
        record.nonce,
        NONCE_BYTES);
    offset += NONCE_BYTES;

    write_be_u16(
        output + offset,
        record.ciphertext_length);
    offset += sizeof(uint16_t);

    memcpy(
        output + offset,
        record.ciphertext,
        record.ciphertext_length);
    offset += record.ciphertext_length;

    memcpy(
        output + offset,
        record.tag,
        TAG_BYTES);
    offset += TAG_BYTES;

    output_length = offset;
    return true;
}

bool deserialize_compact_record(
    const uint8_t *input,
    size_t input_length,
    encrypted_log_record &record) {

    if (input == nullptr ||
        input_length < COMPACT_RECORD_HEADER_BYTES + TAG_BYTES) {
        return false;
    }

    size_t offset = 0;

    const uint16_t magic =
        read_be_u16(input + offset);
    offset += sizeof(uint16_t);

    if (magic != COMPACT_RECORD_MAGIC) {
        return false;
    }

    encrypted_log_record decoded{};

    decoded.format_version = input[offset++];
    decoded.key_generation = input[offset++];

    if (decoded.format_version != FORMAT_VERSION) {
        return false;
    }

    decoded.sequence =
        read_be_u64(input + offset);
    offset += sizeof(uint64_t);

    decoded.timestamp_ms =
        read_be_u32(input + offset);
    offset += sizeof(uint32_t);

    decoded.record_type = input[offset++];

    memcpy(
        decoded.nonce,
        input + offset,
        NONCE_BYTES);
    offset += NONCE_BYTES;

    decoded.ciphertext_length =
        read_be_u16(input + offset);
    offset += sizeof(uint16_t);

    if (decoded.ciphertext_length > MAX_PAYLOAD_BYTES) {
        return false;
    }

    const size_t expected_length =
        COMPACT_RECORD_HEADER_BYTES +
        decoded.ciphertext_length +
        TAG_BYTES;

    if (input_length != expected_length) {
        return false;
    }

    memcpy(
        decoded.ciphertext,
        input + offset,
        decoded.ciphertext_length);
    offset += decoded.ciphertext_length;

    memcpy(
        decoded.tag,
        input + offset,
        TAG_BYTES);

    record = decoded;
    return true;
}
