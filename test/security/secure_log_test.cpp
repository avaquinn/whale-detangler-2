#include "../../encryption/encrypted_log.h"
#include "../../encryption/crypto_backend_desktop.h"
#include "simulated_fram_sequence_store.h"

#include <gtest/gtest.h>

#include <array>
#include <memory>
#include <cstring>

class test_sequence_store final : public sequence_store {
public:
    bool reserve_next_sequence(uint64_t &sequence) override {
        sequence = next_sequence++;
        return true;
    }
private:
    uint64_t next_sequence = 0;
};

class failing_sequence_store final : public sequence_store {
public:
    bool reserve_next_sequence(uint64_t &) override {
        return false;
    }
};


class secure_log_test : public ::testing::Test {
protected:
    void SetUp() override {
        key.fill(0x11);
        nonce_prefix.fill(0x22);

        log = std::make_unique<secure_log>(
            crypto,
            sequence_store,
            key.data(),
            key.size(),
            nonce_prefix.data(),
            nonce_prefix.size()
        );
    }

    crypto_backend_desktop crypto;
    test_sequence_store sequence_store;
    std::array<uint8_t, 32> key{};
    std::array<uint8_t, 4> nonce_prefix{};
    std::unique_ptr<secure_log> log;
};

TEST_F(secure_log_test, round_trip) {
    const uint8_t input[] = {0x10, 0x20, 0x30, 0x40};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    ASSERT_TRUE(log->decrypt_record(record, output, sizeof(output), output_length));
    ASSERT_EQ(output_length, sizeof(input));
    ASSERT_EQ(std::memcmp(output, input, sizeof(input)), 0);
}

TEST_F(secure_log_test, rejects_altered_ciphertext) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    // Modify the ciphertext to simulate an altered record
    record.ciphertext[0] ^= 0x01;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(record, output, sizeof(output), output_length));
}

TEST_F(secure_log_test, rejects_altered_metadata) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(
         1,
         1000,
         input,
         sizeof(input),
         record));

    record.timestamp_ms++;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
         record,
         output,
         sizeof(output),
         output_length));
}

TEST_F(secure_log_test, nonces_are_unique) {
    const uint8_t input[] = {0x01};
    encrypted_log_record first{};
    encrypted_log_record second{};

    ASSERT_TRUE(log->encrypt_record(
         1,
         1000,
         input,
         sizeof(input),
         first));

    ASSERT_TRUE(log->encrypt_record(
         1,
         1001,
         input,
         sizeof(input),
         second));

    EXPECT_NE(
         std::memcmp(
             first.nonce,
             second.nonce,
             sizeof(first.nonce)),
         0);
}

TEST_F(secure_log_test, rejects_altered_tag) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    record.tag[0] ^= 0x01;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, rejects_altered_nonce) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    record.nonce[NONCE_BYTES - 1] ^= 0x01;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, rejects_altered_record_type) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    record.record_type++;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, rejects_altered_sequence) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    record.sequence++;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, rejects_wrong_key) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record record{};
    std::array<uint8_t, AES_KEY_BYTES> other_key{};
    other_key.fill(0x33);

    ASSERT_TRUE(log->encrypt_record(1, 1000, input, sizeof(input), record));

    secure_log other_log(
        crypto,
        sequence_store,
        other_key.data(),
        other_key.size(),
        nonce_prefix.data(),
        nonce_prefix.size());

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(other_log.decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, supports_empty_payload) {
    const uint8_t input = 0;
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(1, 1000, &input, 0, record));
    EXPECT_EQ(record.ciphertext_length, 0);

    uint8_t output = 0;
    uint16_t output_length = 0;

    ASSERT_TRUE(log->decrypt_record(
        record,
        &output,
        sizeof(output),
        output_length));

    EXPECT_EQ(output_length, 0);
}

TEST_F(secure_log_test, supports_maximum_payload) {
    std::array<uint8_t, MAX_PAYLOAD_BYTES> input{};
    for (size_t index = 0; index < input.size(); ++index) {
        input[index] = static_cast<uint8_t>(index);
    }

    encrypted_log_record record{};
    ASSERT_TRUE(log->encrypt_record(
        1,
        1000,
        input.data(),
        static_cast<uint16_t>(input.size()),
        record));

    std::array<uint8_t, MAX_PAYLOAD_BYTES> output{};
    uint16_t output_length = 0;

    ASSERT_TRUE(log->decrypt_record(
        record,
        output.data(),
        static_cast<uint16_t>(output.size()),
        output_length));

    EXPECT_EQ(output_length, input.size());
    EXPECT_EQ(std::memcmp(output.data(), input.data(), input.size()), 0);
}

TEST_F(secure_log_test, rejects_oversized_payload) {
    std::array<uint8_t, MAX_PAYLOAD_BYTES + 1> input{};
    encrypted_log_record record{};

    EXPECT_FALSE(log->encrypt_record(
        1,
        1000,
        input.data(),
        static_cast<uint16_t>(input.size()),
        record));
}

TEST_F(secure_log_test, rejects_small_decryption_buffer) {
    const uint8_t input[] = {0x10, 0x20, 0x30, 0x40};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(
        1, 1000, input, sizeof(input), record));

    uint8_t output[sizeof(input) - 1]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, rejects_unsupported_format_version) {
    const uint8_t input[] = {0x10, 0x20};
    encrypted_log_record record{};

    ASSERT_TRUE(log->encrypt_record(
        1, 1000, input, sizeof(input), record));

    record.format_version++;

    uint8_t output[sizeof(input)]{};
    uint16_t output_length = 0;

    EXPECT_FALSE(log->decrypt_record(
        record,
        output,
        sizeof(output),
        output_length));
}

TEST_F(secure_log_test, sequences_are_monotonic) {
    const uint8_t input[] = {0x01};
    encrypted_log_record first{};
    encrypted_log_record second{};

    ASSERT_TRUE(log->encrypt_record(
        1, 1000, input, sizeof(input), first));

    ASSERT_TRUE(log->encrypt_record(
        1, 1001, input, sizeof(input), second));

    EXPECT_EQ(second.sequence, first.sequence + 1);
}

TEST_F(secure_log_test, rejects_sequence_store_failure) {
    failing_sequence_store store;

    secure_log failing_log(
        crypto,
        store,
        key.data(),
        key.size(),
        nonce_prefix.data(),
        nonce_prefix.size());

    const uint8_t input[] = {0x01};
    encrypted_log_record record{};

    EXPECT_FALSE(failing_log.encrypt_record(
        1, 1000, input, sizeof(input), record));
}

TEST(secure_log_persistence, sequence_continues_after_reboot) {
    simulated_fram_sequence_store::storage persistent_storage{};

    crypto_backend_desktop crypto;
    std::array<uint8_t, AES_KEY_BYTES> key{};
    std::array<uint8_t, NONCE_PREFIX_BYTES> nonce_prefix{};

    key.fill(0x11);
    nonce_prefix.fill(0x22);

    encrypted_log_record before_reboot{};

    {
        simulated_fram_sequence_store store(
            persistent_storage);

        secure_log log(
            crypto,
            store,
            key.data(),
            key.size(),
            nonce_prefix.data(),
            nonce_prefix.size());

        const uint8_t payload[] = {0x01};

        ASSERT_TRUE(log.encrypt_record(
            1,
            1000,
            payload,
            sizeof(payload),
            before_reboot));
    }

    encrypted_log_record after_reboot{};

    {
        simulated_fram_sequence_store store(
            persistent_storage);

        secure_log log(
            crypto,
            store,
            key.data(),
            key.size(),
            nonce_prefix.data(),
            nonce_prefix.size());

        const uint8_t payload[] = {0x02};

        ASSERT_TRUE(log.encrypt_record(
            1,
            2000,
            payload,
            sizeof(payload),
            after_reboot));
    }

    EXPECT_EQ(
        after_reboot.sequence,
        before_reboot.sequence + 1);
}

TEST(secure_log_persistence, fails_closed_on_counter_corruption) {
    simulated_fram_sequence_store::storage persistent_storage{};

    crypto_backend_desktop crypto;
    std::array<uint8_t, AES_KEY_BYTES> key{};
    std::array<uint8_t, NONCE_PREFIX_BYTES> nonce_prefix{};

    key.fill(0x11);
    nonce_prefix.fill(0x22);

    simulated_fram_sequence_store store(persistent_storage);

    secure_log log(
        crypto,
        store,
        key.data(),
        key.size(),
        nonce_prefix.data(),
        nonce_prefix.size());

    const uint8_t payload[] = {0x01};
    encrypted_log_record record{};

    ASSERT_TRUE(log.encrypt_record(
        1, 1000, payload, sizeof(payload), record));

    ASSERT_TRUE(log.encrypt_record(
        1, 1001, payload, sizeof(payload), record));

    store.corrupt_slot(0);

    EXPECT_FALSE(log.encrypt_record(
        1, 1002, payload, sizeof(payload), record));
}

TEST_F(secure_log_test, serializes_and_deserializes_record) {
    const uint8_t input[] = {0x10, 0x20, 0x30};
    encrypted_log_record original{};

    ASSERT_TRUE(log->encrypt_record(
        1,
        1000,
        input,
        sizeof(input),
        original));

    std::array<uint8_t, SERIALIZED_RECORD_BYTES> serialized{};
    size_t serialized_length = 0;

    ASSERT_TRUE(serialize_record(
        original,
        serialized.data(),
        serialized.size(),
        serialized_length));

    EXPECT_EQ(serialized_length, SERIALIZED_RECORD_BYTES);

    encrypted_log_record restored{};

    ASSERT_TRUE(deserialize_record(
        serialized.data(),
        serialized.size(),
        restored));

    EXPECT_EQ(restored.format_version, original.format_version);
    EXPECT_EQ(restored.key_generation, original.key_generation);
    EXPECT_EQ(restored.sequence, original.sequence);
    EXPECT_EQ(restored.timestamp_ms, original.timestamp_ms);
    EXPECT_EQ(restored.record_type, original.record_type);
    EXPECT_EQ(restored.ciphertext_length, original.ciphertext_length);

    EXPECT_EQ(
        memcmp(
            restored.nonce,
            original.nonce,
            NONCE_BYTES),
        0);

    EXPECT_EQ(
        memcmp(
            restored.ciphertext,
            original.ciphertext,
            MAX_PAYLOAD_BYTES),
        0);

    EXPECT_EQ(
        memcmp(
            restored.tag,
            original.tag,
            TAG_BYTES),
        0);
}

TEST_F(secure_log_test, rejects_truncated_serialized_record) {
    std::array<uint8_t, SERIALIZED_RECORD_BYTES - 1> input{};
    encrypted_log_record record{};

    EXPECT_FALSE(deserialize_record(
        input.data(),
        input.size(),
        record));
}

TEST_F(secure_log_test, rejects_invalid_serialized_magic) {
    const uint8_t input[] = {0x00, 0x00};
    encrypted_log_record record{};

    EXPECT_FALSE(deserialize_record(
        input,
        sizeof(input),
        record));
}
