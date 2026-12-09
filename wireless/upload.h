#pragma once

#include "../encryption/encrypted_log.h"

#include <array>
#include <cstddef>
#include <cstdint>

constexpr uint8_t UPLOAD_PROTOCOL_VERSION = 1;
constexpr uint16_t UPLOAD_BATCH_MAGIC = 0x5542;

constexpr size_t MAX_UPLOAD_RECORDS = 4;
constexpr size_t UPLOAD_BATCH_HEADER_BYTES =
    sizeof(uint16_t) +
    sizeof(uint8_t) +
    sizeof(uint32_t) +
    sizeof(uint64_t) +
    sizeof(uint64_t) +
    sizeof(uint64_t) +
    sizeof(uint16_t);
constexpr size_t MAX_UPLOAD_BATCH_BYTES =
    UPLOAD_BATCH_HEADER_BYTES +
    MAX_UPLOAD_RECORDS * SERIALIZED_RECORD_BYTES;

class upload_record_source {
public:
    virtual ~upload_record_source() = default;

    virtual uint64_t first_pending_sequence() const = 0;

    virtual bool read_record(
        uint64_t sequence,
        encrypted_log_record &record) = 0;
};

class upload_cursor {
public:
    virtual ~upload_cursor() = default;

    virtual uint64_t next_sequence() const = 0;

    virtual bool commit(uint64_t next_sequence) = 0;
};

struct upload_batch {
    uint32_t device_id = 0;
    uint64_t batch_id = 0;
    uint64_t first_sequence = 0;
    uint64_t last_sequence = 0;
    uint16_t record_count = 0;
    size_t serialized_length = 0;

    std::array<uint8_t, MAX_UPLOAD_BATCH_BYTES> serialized{};
};

struct upload_response {
    uint8_t protocol_version = 0;
    uint32_t device_id = 0;
    uint64_t batch_id = 0;
    uint64_t highest_accepted_sequence = 0;
    uint8_t result = 0;
};

class upload_transport {
public:
    virtual ~upload_transport() = default;

    virtual bool connect() = 0;

    virtual bool post_batch(
        const uint8_t *request,
        size_t request_length,
        upload_response &response) = 0;

    virtual void disconnect() = 0;
};

bool build_upload_batch(
    upload_record_source &source,
    upload_cursor &cursor,
    uint32_t device_id,
    uint64_t batch_id,
    upload_batch &batch);

bool valid_upload_response(
    const upload_response &response,
    const upload_batch &batch);
