#include "encrypted_log.h"
#include "firmware_crypto.h"

#include <cstring>

constexpr size_t ASSOC_DATA_BYTES =
    sizeof(uint8_t) +
    sizeof(uint8_t) +
    sizeof(uint64_t) +
    sizeof(uint32_t) +
    sizeof(uint8_t);

uint16_t read_be_u16(const uint8_t *input) {
    return static_cast<uint16_t>(
        (static_cast<uint16_t>(input[0]) << 8) |
        static_cast<uint16_t>(input[1]));
}

uint32_t read_be_u32(const uint8_t *input) {
    return
        (static_cast<uint32_t>(input[0]) << 24) |
        (static_cast<uint32_t>(input[1]) << 16) |
        (static_cast<uint32_t>(input[2]) << 8) |
        static_cast<uint32_t>(input[3]);
}

void write_be_u32(uint8_t *output, uint32_t value) {
    output[0] = static_cast<uint8_t>((value >> 24) & 0xff);
    output[1] = static_cast<uint8_t>((value >> 16) & 0xff);
    output[2] = static_cast<uint8_t>((value >> 8) & 0xff);
    output[3] = static_cast<uint8_t>(value & 0xff);
}

uint64_t read_be_u64(const uint8_t *input) {
    uint64_t value = 0;

    for (size_t index = 0; index < sizeof(uint64_t); ++index) {
        value = (value << 8) | input[index];
    }

    return value;
}

void write_be_u64(uint8_t *output, uint64_t value) {
    for (int index = 7; index >= 0; --index) {
        output[index] = static_cast<uint8_t>(value & 0xff);
        value >>= 8;
    }
}

secure_log::secure_log(
    firmware_crypto &crypto,
    sequence_store &sequence_store,
    const uint8_t *key,
    size_t key_length,
    const uint8_t *nonce_prefix,
    size_t nonce_prefix_length
) : _crypto(crypto),
    _store(sequence_store),
    _key(key),
    _key_length(key_length)
{
    if (nonce_prefix_length == NONCE_PREFIX_BYTES) {
        memcpy(_nonce_prefix, nonce_prefix, NONCE_PREFIX_BYTES);
    }
}

bool secure_log::create_assoc_data(
    const encrypted_log_record &record,
    uint8_t *output,
    size_t output_capacity,
    size_t &output_length) const {
    if (output_capacity < ASSOC_DATA_BYTES) {
        return false;
    }

    size_t offset = 0;

    output[offset++] = record.format_version;
    output[offset++] = record.key_generation;

    write_be_u64(output + offset, record.sequence);
    offset += sizeof(uint64_t);

    write_be_u32(output + offset, record.timestamp_ms);
    offset += sizeof(uint32_t);

    output[offset++] = record.record_type;

    output_length = offset;
    return true;
}

bool secure_log::encrypt_record(
    uint8_t record_type,
    uint32_t timestamp_ms,
    const uint8_t *plaintext,
    uint16_t plaintext_length,
    encrypted_log_record &output) {

    if (_key == nullptr ||
        _key_length != AES_KEY_BYTES ||
        plaintext == nullptr ||
        plaintext_length > MAX_PAYLOAD_BYTES) {
        return false;
    }

    uint64_t sequence = 0;
    if (!_store.reserve_next_sequence(sequence)) {
        return false;
    }

    output = {};
    output.format_version = FORMAT_VERSION;
    output.key_generation = 1;
    output.sequence = sequence;
    output.timestamp_ms = timestamp_ms;
    output.record_type = record_type;
    output.ciphertext_length = plaintext_length;

    memcpy(output.nonce, _nonce_prefix, NONCE_PREFIX_BYTES);

    for (int index = 0; index < 8; ++index) {
        output.nonce[4 + index] =
            static_cast<uint8_t>(sequence >> (56 - index * 8));
    }

    uint8_t associated_data[32]{};
    std::size_t associated_data_length = 0;

    if (!create_assoc_data(
            output,
            associated_data,
            sizeof(associated_data),
            associated_data_length)) {
        return false;
    }

    return _crypto.encrypt(
        _key,
        _key_length,
        output.nonce,
        sizeof(output.nonce),
        associated_data,
        associated_data_length,
        plaintext,
        plaintext_length,
        output.ciphertext,
        output.tag,
        sizeof(output.tag));
}

bool secure_log::decrypt_record(
    const encrypted_log_record &record,
    uint8_t *plaintext,
    uint16_t plaintext_capacity,
    uint16_t &plaintext_length) {

    plaintext_length = 0;
    if (record.format_version != FORMAT_VERSION ||
        record.ciphertext_length > MAX_PAYLOAD_BYTES ||
        record.ciphertext_length > plaintext_capacity ||
        plaintext == nullptr) {
        return false;
    }

    uint8_t associated_data[32]{};
    std::size_t associated_data_length = 0;

    if (!create_assoc_data(
        record,
        associated_data,
        sizeof(associated_data),
        associated_data_length)) {
        return false;
    }

    if (!_crypto.decrypt(
        _key,
        _key_length,
        record.nonce,
        sizeof(record.nonce),
        associated_data,
        associated_data_length,
        record.ciphertext,
        record.ciphertext_length,
        record.tag,
        sizeof(record.tag),
        plaintext)) {
        return false;
    }

    plaintext_length = record.ciphertext_length;
    return true;
}

bool serialize_record(const encrypted_log_record &record, uint8_t *output, size_t output_capacity, size_t &output_length) {
    output_length = 0;

    if (output == nullptr ||
        output_capacity < SERIALIZED_RECORD_BYTES ||
        record.format_version != FORMAT_VERSION ||
        record.ciphertext_length > MAX_PAYLOAD_BYTES) {
        return false;
    }

    size_t offset = 0;

    output[offset++] =
        static_cast<uint8_t>(ENCRYPTED_RECORD_MAGIC >> 8);
    output[offset++] =
        static_cast<uint8_t>(ENCRYPTED_RECORD_MAGIC & 0xff);

    output[offset++] = record.format_version;
    output[offset++] = record.key_generation;

    write_be_u64(output + offset, record.sequence);
    offset += sizeof(uint64_t);

    write_be_u32(output + offset, record.timestamp_ms);
    offset += sizeof(uint32_t);

    output[offset++] = record.record_type;

    memcpy(output + offset, record.nonce, NONCE_BYTES);
    offset += NONCE_BYTES;

    output[offset++] =
        static_cast<uint8_t>(record.ciphertext_length >> 8);
    output[offset++] =
           static_cast<uint8_t>(record.ciphertext_length & 0xff);

    memcpy(
        output + offset,
        record.ciphertext,
        MAX_PAYLOAD_BYTES);
    offset += MAX_PAYLOAD_BYTES;

    memcpy(output + offset, record.tag, TAG_BYTES);
    offset += TAG_BYTES;

    output_length = offset;
    return true;
}

bool deserialize_record(const uint8_t *input, size_t input_length, encrypted_log_record &record) {
    if (input == nullptr ||
        input_length != SERIALIZED_RECORD_BYTES) {
        return false;
    }

    size_t offset = 0;

    const uint16_t magic = read_be_u16(input + offset);
    offset += sizeof(uint16_t);

    if (magic != ENCRYPTED_RECORD_MAGIC) {
        return false;
    }

    encrypted_log_record decoded{};

    decoded.format_version = input[offset++];
    decoded.key_generation = input[offset++];

    if (decoded.format_version != FORMAT_VERSION) {
        return false;
    }

    decoded.sequence = read_be_u64(input + offset);
    offset += sizeof(uint64_t);

    decoded.timestamp_ms = read_be_u32(input + offset);
    offset += sizeof(uint32_t);

    decoded.record_type = input[offset++];

    std::memcpy(decoded.nonce, input + offset, NONCE_BYTES);
    offset += NONCE_BYTES;

    decoded.ciphertext_length = read_be_u16(input + offset);
    offset += sizeof(uint16_t);

    if (decoded.ciphertext_length > MAX_PAYLOAD_BYTES) {
        return false;
    }

    memcpy(
        decoded.ciphertext,
        input + offset,
        MAX_PAYLOAD_BYTES);
    offset += MAX_PAYLOAD_BYTES;

    memcpy(decoded.tag, input + offset, TAG_BYTES);

    record = decoded;
    return true;
}
