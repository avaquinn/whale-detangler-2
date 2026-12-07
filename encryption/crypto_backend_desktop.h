#pragma once

#include "firmware_crypto.h"

class crypto_backend_desktop final : public firmware_crypto {
public:
    bool random_bytes(uint8_t *output, size_t length) override;

    bool encrypt(const uint8_t *key, std::size_t key_length,
        const uint8_t *nonce, std::size_t nonce_length,
        const uint8_t *aad, std::size_t aad_length,
        const uint8_t *plaintext, std::size_t plaintext_length,
        uint8_t *ciphertext, uint8_t *tag,
        std::size_t tag_length) override;

    bool decrypt(const uint8_t *key, std::size_t key_length,
        const uint8_t *nonce, std::size_t nonce_length,
        const uint8_t *aad, std::size_t aad_length,
        const uint8_t *ciphertext, std::size_t ciphertext_length,
        const uint8_t *tag, std::size_t tag_length,
        uint8_t *plaintext) override;
};
