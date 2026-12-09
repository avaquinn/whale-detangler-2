#pragma once

#include "compact_record.h"

class encrypted_record_storage {
public:
    virtual ~encrypted_record_storage() = default;

    virtual bool append(
        const encrypted_log_record &record) = 0;

    virtual bool read(
        uint64_t sequence,
        encrypted_log_record &record) = 0;

    virtual uint64_t first_sequence() const = 0;
    virtual uint64_t next_sequence() const = 0;
};
