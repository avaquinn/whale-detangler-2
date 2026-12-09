#include "upload_service.h"

upload_service::upload_service(
    upload_record_source &source,
    upload_cursor &cursor,
    upload_transport &transport,
    uint32_t device_id)
    : source_(source),
      cursor_(cursor),
      transport_(transport),
      device_id_(device_id) {}

bool upload_service::upload_once() {
    upload_batch batch{};

    if (!build_upload_batch(
            source_,
            cursor_,
            device_id_,
            next_batch_id_,
            batch)) {
        return false;
    }

    if (!transport_.connect()) {
        return false;
    }

    upload_response response{};

    const bool sent = transport_.post_batch(
        batch.serialized.data(),
        batch.serialized_length,
        response);

    transport_.disconnect();

    if (!sent) {
        return false;
    }

    if (!valid_upload_response(response, batch)) {
        return false;
    }

    if (!cursor_.commit(
            response.highest_accepted_sequence + 1)) {
        return false;
    }

    next_batch_id_++;
    return true;
}
