#include "../../wireless/upload_service.h"
#include <vector>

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
        connected_ = should_connect_;
        return connected_;
    }

    bool post_batch(
        const uint8_t *,
        size_t,
        upload_response &response) override {

        if (!connected_ || !should_send_) {
            return false;
        }

        response.protocol_version = UPLOAD_PROTOCOL_VERSION;
        response.device_id = device_id_;
        response.batch_id = batch_id_;
        response.highest_accepted_sequence = highest_sequence_;
        response.result = 0;
        return true;
    }

    void disconnect() override {
        connected_ = false;
    }

    bool should_connect_ = true;
    bool should_send_ = true;
    bool connected_ = false;

    uint32_t device_id_ = 1234;
    uint64_t batch_id_ = 1;
    uint64_t highest_sequence_ = 0;
};
