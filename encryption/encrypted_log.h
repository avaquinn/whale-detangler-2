#pragma once

#include "firmware_crypto.h"

#include <cstddef>
#include <cstdint>

constexpr uint8_t FORMAT_VERSION = 1;
constexpr size_t AES_KEY_BYTES = 32;
constexpr size_t NONCE_BYTES = 12;
constexpr size_t NONCE_PREFIX_BYTES = 4;
constexpr size_t TAG_BYTES = 16;
constexpr size_t MAX_PAYLOAD_BYTES = 512;
constexpr uint16_t ENCRYPTED_RECORD_MAGIC = 0x454C;
constexpr size_t SERIALIZED_RECORD_HEADER_BYTES =
    sizeof(uint16_t) +
    sizeof(uint8_t) +
    sizeof(uint8_t) +
    sizeof(uint64_t) +
    sizeof(uint32_t) +
    sizeof(uint8_t) +
    NONCE_BYTES +
    sizeof(uint16_t);
constexpr size_t SERIALIZED_RECORD_BYTES =
    SERIALIZED_RECORD_HEADER_BYTES +
    MAX_PAYLOAD_BYTES +
    TAG_BYTES;

class sequence_store {
public:
    virtual ~sequence_store() = default;

    virtual bool reserve_next_sequence(uint64_t& sequence) = 0;
};

struct encrypted_log_record {
    uint8_t format_version = FORMAT_VERSION;
    uint8_t key_generation = 1;
    uint64_t sequence = 0;
    uint32_t timestamp_ms = 0;
    uint8_t record_type = 0;
    uint8_t nonce[NONCE_BYTES]{};
    uint16_t ciphertext_length = 0;
    uint8_t ciphertext[MAX_PAYLOAD_BYTES]{};
    uint8_t tag[TAG_BYTES]{};
};

class secure_log{
public:
    secure_log(
        firmware_crypto &crypto,
        sequence_store& store,
        const uint8_t *key,
        size_t key_length,
        const uint8_t *nonce_prefix,
        size_t nonce_prefix_length
    );

    bool encrypt_record(
        uint8_t record_type,
        uint32_t timestamp_ms,
        const uint8_t *plaintext,
        uint16_t plaintext_length,
        encrypted_log_record &output
    );

    bool decrypt_record(
        const encrypted_log_record &record,
        uint8_t *plaintext,
        uint16_t plaintext_capacity,
        uint16_t &plaintext_length
    );

private:
    bool create_assoc_data(
        const encrypted_log_record &record,
        uint8_t *output,
        size_t output_capacity,
        size_t &output_length
    ) const;

    firmware_crypto &_crypto;
    sequence_store &_store;
    const uint8_t *_key;
    size_t _key_length;
    uint8_t _nonce_prefix[NONCE_PREFIX_BYTES]{};
};

bool serialize_record(
    const encrypted_log_record &record,
    uint8_t *output,
    size_t output_capacity,
    size_t &output_length);

bool deserialize_record(
    const uint8_t *input,
    size_t input_length,
    encrypted_log_record &record);
