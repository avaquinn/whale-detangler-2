#include <gtest/gtest.h>
#include "memory_encrypted_record_storage.h"
#include "../../encryption/encrypted_log.h"
#include "../../encryption/crypto_backend_desktop.h"
#include "simulated_fram_sequence_store.h"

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
