#pragma once

#include "upload.h"

class upload_service {
public:
    upload_service(
        upload_record_source &source,
        upload_cursor &cursor,
        upload_transport &transport,
        uint32_t device_id);

    bool upload_once();

private:
    upload_record_source &source_;
    upload_cursor &cursor_;
    upload_transport &transport_;
    uint32_t device_id_;
    uint64_t next_batch_id_ = 1;
};
