#include "upload.h"

#include <cstring>

void write_be_u16(uint8_t *output, uint16_t value) {
    output[0] = static_cast<uint8_t>((value >> 8) & 0xff);
    output[1] = static_cast<uint8_t>(value & 0xff);
}

void write_be_u32(uint8_t *output, uint32_t value) {
    output[0] = static_cast<uint8_t>((value >> 24) & 0xff);
    output[1] = static_cast<uint8_t>((value >> 16) & 0xff);
    output[2] = static_cast<uint8_t>((value >> 8) & 0xff);
    output[3] = static_cast<uint8_t>(value & 0xff);
}

void write_be_u64(uint8_t *output, uint64_t value) {
    for (int index = 7; index >= 0; --index) {
        output[index] = static_cast<uint8_t>(value & 0xff);
        value >>= 8;
    }
}

bool build_upload_batch(
    upload_record_source &source,
    upload_cursor &cursor,
    uint32_t device_id,
    uint64_t batch_id,
    upload_batch &batch) {

    batch = {};
    batch.device_id = device_id;
    batch.batch_id = batch_id;

    const uint64_t first_sequence = cursor.next_sequence();
    batch.first_sequence = first_sequence;

    size_t offset = UPLOAD_BATCH_HEADER_BYTES;
    uint64_t sequence = first_sequence;

    for (size_t index = 0; index < MAX_UPLOAD_RECORDS; ++index) {
        encrypted_log_record record{};

        if (!source.read_record(sequence, record)) {
            break;
        }

        if (record.sequence != sequence) {
            return false;
        }

        if (offset + SERIALIZED_RECORD_BYTES >
            batch.serialized.size()) {
            return false;
        }

        size_t serialized_record_length = 0;

        if (!serialize_record(
                record,
                batch.serialized.data() + offset,
                batch.serialized.size() - offset,
                serialized_record_length)) {
            return false;
        }

        if (serialized_record_length != SERIALIZED_RECORD_BYTES) {
            return false;
        }

        offset += serialized_record_length;
        batch.last_sequence = sequence;
        batch.record_count++;
        sequence++;
    }

    if (batch.record_count == 0) {
        return false;
    }

    size_t header_offset = 0;

    write_be_u16(
        batch.serialized.data() + header_offset,
        UPLOAD_BATCH_MAGIC);
    header_offset += sizeof(uint16_t);

    batch.serialized[header_offset++] = UPLOAD_PROTOCOL_VERSION;

    write_be_u32(
        batch.serialized.data() + header_offset,
        batch.device_id);
    header_offset += sizeof(uint32_t);

    write_be_u64(
        batch.serialized.data() + header_offset,
        batch.batch_id);
    header_offset += sizeof(uint64_t);

    write_be_u64(
        batch.serialized.data() + header_offset,
        batch.first_sequence);
    header_offset += sizeof(uint64_t);

    write_be_u64(
        batch.serialized.data() + header_offset,
        batch.last_sequence);
    header_offset += sizeof(uint64_t);

    write_be_u16(
        batch.serialized.data() + header_offset,
        batch.record_count);

    batch.serialized_length = offset;
    return true;
}

bool valid_upload_response(
    const upload_response &response,
    const upload_batch &batch) {

    if (response.protocol_version != UPLOAD_PROTOCOL_VERSION) {
        return false;
    }

    if (response.device_id != batch.device_id) {
        return false;
    }

    if (response.batch_id != batch.batch_id) {
        return false;
    }

    if (response.result != 0) {
        return false;
    }

    if (response.highest_accepted_sequence <
        batch.first_sequence) {
        return false;
    }

    if (response.highest_accepted_sequence >
        batch.last_sequence) {
        return false;
    }

    return true;
}
