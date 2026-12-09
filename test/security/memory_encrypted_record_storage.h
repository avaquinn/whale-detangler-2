#pragma once

#include "../../encryption/encrypted_record_storage.h"

#include <array>
#include <cstddef>
#include <cstdint>

constexpr size_t MEMORY_STORE_RECORDS = 16;

class memory_encrypted_record_storage final
    : public encrypted_record_storage {
public:
    bool append(
        const encrypted_log_record &record) override {

        if (count_ >= MEMORY_STORE_RECORDS) {
            return false;
        }

        size_t serialized_length = 0;

        if (!serialize_compact_record(
                record,
                records_[count_].data(),
                records_[count_].size(),
                serialized_length)) {
            return false;
        }

        lengths_[count_] = serialized_length;
        count_++;
        return true;
    }

    bool read(
        uint64_t sequence,
        encrypted_log_record &record) override {

        for (size_t index = 0; index < count_; ++index) {
            encrypted_log_record candidate{};

            if (!deserialize_compact_record(
                    records_[index].data(),
                    lengths_[index],
                    candidate)) {
                return false;
            }

            if (candidate.sequence == sequence) {
                record = candidate;
                return true;
            }
        }

        return false;
    }

    uint64_t first_sequence() const override {
        if (count_ == 0) {
            return 0;
        }

        encrypted_log_record record{};

        if (!deserialize_compact_record(
                records_[0].data(),
                lengths_[0],
                record)) {
            return 0;
        }

        return record.sequence;
    }

    uint64_t next_sequence() const override {
        if (count_ == 0) {
            return 0;
        }

        encrypted_log_record record{};

        if (!deserialize_compact_record(
                records_[count_ - 1].data(),
                lengths_[count_ - 1],
                record)) {
            return 0;
        }

        return record.sequence + 1;
    }

    size_t count() const {
        return count_;
    }

private:
    std::array<
        std::array<uint8_t, MAX_COMPACT_RECORD_BYTES>,
        MEMORY_STORE_RECORDS> records_{};

    std::array<size_t, MEMORY_STORE_RECORDS> lengths_{};
    size_t count_ = 0;
};
