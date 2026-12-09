#include <gtest/gtest.h>
#include "memory_encrypted_record_storage.h"
#include "../../encryption/encrypted_log.h"
#include "../../encryption/crypto_backend_desktop.h"
#include "simulated_fram_sequence_store.h"
#include "../../encryption/compact_record.h"

#include <array>
#include <cstring>

struct storage_test_context {
    crypto_backend_desktop crypto;
    simulated_fram_sequence_store::storage persistent_storage{};
    simulated_fram_sequence_store sequence_store;
    std::array<uint8_t, AES_KEY_BYTES> key{};
    std::array<uint8_t, NONCE_PREFIX_BYTES> nonce_prefix{};
    secure_log log;
    memory_encrypted_record_storage storage;

    storage_test_context()
        : sequence_store(persistent_storage),
          log(
              crypto,
              sequence_store,
              key.data(),
              key.size(),
              nonce_prefix.data(),
              nonce_prefix.size()) {

        key.fill(0x11);
        nonce_prefix.fill(0x22);
    }
};

encrypted_log_record make_record(
    storage_test_context &context,
    uint16_t length,
    uint8_t record_type = 1) {

    std::array<uint8_t, MAX_PAYLOAD_BYTES> plaintext{};

    for (size_t index = 0; index < length; ++index) {
        plaintext[index] = static_cast<uint8_t>(index);
    }

    encrypted_log_record record{};

    EXPECT_TRUE(context.log.encrypt_record(
        record_type,
        1000,
        plaintext.data(),
        length,
        record));

    return record;
}

TEST(encrypted_record_storage, round_trip) {
    crypto_backend_desktop crypto;
    simulated_fram_sequence_store::storage persistent_storage{};

    simulated_fram_sequence_store sequence_store(
        persistent_storage);

    std::array<uint8_t, AES_KEY_BYTES> key{};
    std::array<uint8_t, NONCE_PREFIX_BYTES> nonce_prefix{};

    key.fill(0x11);
    nonce_prefix.fill(0x22);

    secure_log log(
        crypto,
        sequence_store,
        key.data(),
        key.size(),
        nonce_prefix.data(),
        nonce_prefix.size());

    memory_encrypted_record_storage storage;

    const uint8_t input[] = {
        0x10, 0x20, 0x30, 0x40
    };

    encrypted_log_record encrypted{};

    ASSERT_TRUE(log.encrypt_record(
        1,
        1000,
        input,
        sizeof(input),
        encrypted));

    ASSERT_TRUE(storage.append(encrypted));

    encrypted_log_record restored{};

    ASSERT_TRUE(storage.read(
        encrypted.sequence,
        restored));

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    ASSERT_TRUE(log.decrypt_record(
        restored,
        output,
        sizeof(output),
        output_length));

    EXPECT_EQ(output_length, sizeof(input));
    EXPECT_EQ(
        memcmp(output, input, sizeof(input)),
        0);
}

TEST(encrypted_record_storage, supports_empty_payload) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 0);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    encrypted_log_record restored{};

    ASSERT_TRUE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));

    EXPECT_EQ(restored.sequence, original.sequence);
    EXPECT_EQ(restored.ciphertext_length, 0);
}

TEST(encrypted_record_storage, supports_maximum_payload) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, MAX_PAYLOAD_BYTES);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    EXPECT_EQ(
        serialized_length,
        COMPACT_RECORD_HEADER_BYTES +
            MAX_PAYLOAD_BYTES +
            TAG_BYTES);

    encrypted_log_record restored{};

    ASSERT_TRUE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));

    EXPECT_EQ(
        std::memcmp(
            restored.ciphertext,
            original.ciphertext,
            MAX_PAYLOAD_BYTES),
        0);
}

TEST(encrypted_record_storage, rejects_truncated_record) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 4);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    encrypted_log_record restored{};

    EXPECT_FALSE(deserialize_compact_record(
        serialized.data(),
        serialized_length - 1,
        restored));
}

TEST(encrypted_record_storage, rejects_invalid_magic) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 4);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    serialized[0] ^= 0x01;

    encrypted_log_record restored{};

    EXPECT_FALSE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));
}

TEST(encrypted_record_storage, rejects_invalid_format_version) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 4);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    // Magic occupies bytes 0-1; format version is byte 2.
    serialized[2]++;

    encrypted_log_record restored{};

    EXPECT_FALSE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));
}

TEST(encrypted_record_storage, rejects_invalid_ciphertext_length) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 4);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    // The ciphertext length field begins at byte 29.
    serialized[29] = 0xff;
    serialized[30] = 0xff;

    encrypted_log_record restored{};

    EXPECT_FALSE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));
}

TEST(encrypted_record_storage, rejects_tampered_ciphertext) {
    storage_test_context context;

    const uint8_t plaintext[] = {
        0x10, 0x20, 0x30, 0x40
    };

    encrypted_log_record record{};

    ASSERT_TRUE(context.log.encrypt_record(
        1,
        1000,
        plaintext,
        sizeof(plaintext),
        record));

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        record,
        serialized.data(),
        serialized.size(),
        serialized_length));

    // Header is 31 bytes, so ciphertext begins at offset 31.
    serialized[COMPACT_RECORD_HEADER_BYTES] ^= 0x01;

    encrypted_log_record restored{};

    ASSERT_TRUE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));

    uint8_t output[sizeof(plaintext)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(context.log.decrypt_record(
        restored,
        output,
        sizeof(output),
        output_length));
}

TEST(encrypted_record_storage, rejects_tampered_tag) {
    storage_test_context context;

    encrypted_log_record original =
        make_record(context, 4);

    std::array<uint8_t, MAX_COMPACT_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_compact_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    serialized[serialized_length - 1] ^= 0x01;

    encrypted_log_record restored{};

    ASSERT_TRUE(deserialize_compact_record(
        serialized.data(),
        serialized_length,
        restored));

    uint8_t output[4]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(context.log.decrypt_record(
        restored,
        output,
        sizeof(output),
        output_length));
}

TEST(encrypted_record_storage, stores_multiple_records) {
    storage_test_context context;

    encrypted_log_record first =
        make_record(context, 4);

    encrypted_log_record second =
        make_record(context, 8);

    ASSERT_TRUE(context.storage.append(first));
    ASSERT_TRUE(context.storage.append(second));

    encrypted_log_record restored_first{};
    encrypted_log_record restored_second{};

    ASSERT_TRUE(context.storage.read(
        first.sequence,
        restored_first));

    ASSERT_TRUE(context.storage.read(
        second.sequence,
        restored_second));

    EXPECT_EQ(
        restored_first.sequence,
        first.sequence);

    EXPECT_EQ(
        restored_second.sequence,
        second.sequence);

    EXPECT_EQ(
        context.storage.first_sequence(),
        first.sequence);

    EXPECT_EQ(
        context.storage.next_sequence(),
        second.sequence + 1);
}

TEST(encrypted_record_storage, rejects_storage_overflow) {
    storage_test_context context;

    for (size_t index = 0;
         index < MEMORY_STORE_RECORDS;
         ++index) {
        encrypted_log_record record =
            make_record(context, 4);

        ASSERT_TRUE(context.storage.append(record));
    }

    encrypted_log_record extra =
        make_record(context, 4);

    EXPECT_FALSE(context.storage.append(extra));
    EXPECT_EQ(
        context.storage.count(),
        MEMORY_STORE_RECORDS);
}
