#include "../../util/byte_order.h"
#include "../../wireless/upload_service.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

constexpr uint32_t TEST_DEVICE_ID = 1234;

class memory_cursor final : public upload_cursor {
public:
    uint64_t next_sequence() const override {
        return next_sequence_;
    }

    bool commit(uint64_t next_sequence) override {
        if (next_sequence < next_sequence_) {
            return false;
        }

        next_sequence_ = next_sequence;
        return true;
    }

private:
    uint64_t next_sequence_ = 0;
};

class memory_record_source final : public upload_record_source {
public:
    explicit memory_record_source(
        const std::vector<encrypted_log_record> &records)
        : records_(records) {}

    uint64_t first_pending_sequence() const override {
        return records_.empty() ? 0 : records_.front().sequence;
    }

    bool read_record(
        uint64_t sequence,
        encrypted_log_record &record) override {

        for (const encrypted_log_record &candidate : records_) {
            if (candidate.sequence == sequence) {
                record = candidate;
                return true;
            }
        }

        return false;
    }

private:
    const std::vector<encrypted_log_record> &records_;
};

class fake_upload_transport final : public upload_transport {
public:
    bool connect() override {
        connect_count++;
        connected = should_connect;
        return connected;
    }

    bool post_batch(
        const uint8_t *request,
        size_t request_length,
        upload_response &response) override {

        post_count++;

        if (!connected || !should_send) {
            return false;
        }

        if (request == nullptr ||
            request_length < UPLOAD_BATCH_HEADER_BYTES) {
            return false;
        }

        last_request.assign(
            request,
            request + request_length);

        response.protocol_version =
            request[2];

        response.device_id =
            read_be_u32(request + 3);

        response.batch_id =
            read_be_u64(request + 7);

        response.highest_accepted_sequence =
            read_be_u64(request + 23);

        response.result = result;

        if (override_device_id) {
            response.device_id = overridden_device_id;
        }

        if (override_batch_id) {
            response.batch_id = overridden_batch_id;
        }

        if (override_highest_sequence) {
            response.highest_accepted_sequence =
                overridden_highest_sequence;
        }

        return true;
    }

    void disconnect() override {
        disconnect_count++;
        connected = false;
    }

    bool should_connect = true;
    bool should_send = true;
    bool connected = false;

    uint8_t result = 0;

    bool override_device_id = false;
    uint32_t overridden_device_id = 0;

    bool override_batch_id = false;
    uint64_t overridden_batch_id = 0;

    bool override_highest_sequence = false;
    uint64_t overridden_highest_sequence = 0;

    size_t connect_count = 0;
    size_t post_count = 0;
    size_t disconnect_count = 0;

    std::vector<uint8_t> last_request;
};

std::vector<encrypted_log_record> make_records(size_t count) {
    std::vector<encrypted_log_record> records;

    for (size_t index = 0; index < count; ++index) {
        encrypted_log_record record{};
        record.sequence = static_cast<uint64_t>(index);
        record.record_type = 1;
        record.timestamp_ms =
            static_cast<uint32_t>(index * 1000);

        records.push_back(record);
    }

    return records;
}

TEST(upload_service, uploads_pending_records) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    ASSERT_TRUE(service.upload_once());

    EXPECT_EQ(cursor.next_sequence(), 3);
    EXPECT_EQ(transport.connect_count, 1);
    EXPECT_EQ(transport.post_count, 1);
    EXPECT_EQ(transport.disconnect_count, 1);
}

TEST(upload_service, does_not_advance_cursor_after_connection_failure) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;
    transport.should_connect = false;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
    EXPECT_EQ(transport.post_count, 0);
}

TEST(upload_service, does_not_advance_cursor_after_send_failure) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;
    transport.should_send = false;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
    EXPECT_EQ(transport.post_count, 1);
}

TEST(upload_service, rejects_wrong_device_acknowledgement) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    transport.override_device_id = true;
    transport.overridden_device_id = 9999;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
}

TEST(upload_service, rejects_wrong_batch_acknowledgement) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    transport.override_batch_id = true;
    transport.overridden_batch_id = 9999;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
}

TEST(upload_service, rejects_acknowledgement_beyond_batch) {
    const std::vector<encrypted_log_record> records =
        make_records(3);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    transport.override_highest_sequence = true;
    transport.overridden_highest_sequence = 9999;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
}

TEST(upload_service, empty_source_does_not_connect) {
    const std::vector<encrypted_log_record> records{};

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    EXPECT_FALSE(service.upload_once());
    EXPECT_EQ(cursor.next_sequence(), 0);
    EXPECT_EQ(transport.connect_count, 0);
    EXPECT_EQ(transport.post_count, 0);
}

TEST(upload_service, limits_batch_to_maximum_record_count) {
    const std::vector<encrypted_log_record> records =
        make_records(MAX_UPLOAD_RECORDS + 2);

    memory_record_source source(records);
    memory_cursor cursor;
    fake_upload_transport transport;

    upload_service service(
        source,
        cursor,
        transport,
        TEST_DEVICE_ID);

    ASSERT_TRUE(service.upload_once());

    EXPECT_EQ(cursor.next_sequence(), MAX_UPLOAD_RECORDS);
    ASSERT_GE(
        transport.last_request.size(),
        UPLOAD_BATCH_HEADER_BYTES);

    const uint16_t record_count =
        read_be_u16(
            transport.last_request.data() + 31);

    EXPECT_EQ(record_count, MAX_UPLOAD_RECORDS);
}
