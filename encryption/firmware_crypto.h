#pragma once

#include <cstddef>
#include <cstdint>

class firmware_crypto {
public:
    virtual ~firmware_crypto() = default;

    virtual bool random_bytes(
        uint8_t *output,
        size_t length) = 0;

    virtual bool encrypt(
        const uint8_t *key,
        size_t key_length,
        const uint8_t *nonce,
        size_t nonce_length,
        const uint8_t *aad,
        size_t aad_length,
        const uint8_t *plaintext,
        size_t plaintext_length,
        uint8_t *ciphertext,
        uint8_t *tag,
        size_t tag_length) = 0;

    virtual bool decrypt(
        const uint8_t *key,
        size_t key_length,
        const uint8_t *nonce,
        size_t nonce_length,
        const uint8_t *aad,
        size_t aad_length,
        const uint8_t *ciphertext,
        size_t ciphertext_length,
        const uint8_t *tag,
        size_t tag_length,
        uint8_t *plaintext) = 0;
};
