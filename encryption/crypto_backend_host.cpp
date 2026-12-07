#include "crypto_backend_desktop.h"

#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/rand.h>

#include <limits>

bool crypto_backend_desktop::random_bytes(uint8_t *output, size_t length) {
    if (length > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
       return false;
     }

     return RAND_bytes(
                output,
                static_cast<int>(length)) == 1;
}

bool crypto_backend_desktop::encrypt(const uint8_t *key, std::size_t key_length, const uint8_t *nonce, std::size_t nonce_length, const uint8_t *aad, std::size_t aad_length, const uint8_t *plaintext, std::size_t plaintext_length, uint8_t *ciphertext, uint8_t *tag, std::size_t tag_length) {
    if (key_length != 32 || tag_length != 16) {
        return false;
    }

    EVP_CIPHER_CTX *context = EVP_CIPHER_CTX_new();
    if (context == nullptr) {
        return false;
    }

    bool success = false;
    int written = 0;
    int final_written = 0;

    do {
        if (EVP_EncryptInit_ex(
                context,
                EVP_aes_256_gcm(),
                nullptr,
                nullptr,
                nullptr) != 1) {
          break;
        }

        if (EVP_CIPHER_CTX_ctrl(
                context,
                EVP_CTRL_GCM_SET_IVLEN,
                static_cast<int>(nonce_length),
                nullptr) != 1) {
          break;
        }

        if (EVP_EncryptInit_ex(
                context,
                nullptr,
                nullptr,
                key,
                nonce) != 1) {
          break;
        }

        if (EVP_EncryptUpdate(
                context,
                nullptr,
                &written,
                aad,
                static_cast<int>(aad_length)) != 1) {
          break;
        }

        if (EVP_EncryptUpdate(
                context,
                ciphertext,
                &written,
                plaintext,
                static_cast<int>(plaintext_length)) != 1) {
          break;
        }

        if (EVP_EncryptFinal_ex(
                context,
                ciphertext + written,
                &final_written) != 1) {
          break;
        }

        if (EVP_CIPHER_CTX_ctrl(
                context,
                EVP_CTRL_GCM_GET_TAG,
                static_cast<int>(tag_length),
                tag) != 1) {
          break;
        }

        success = true;
      } while (false);

      EVP_CIPHER_CTX_free(context);
      return success;
}

bool crypto_backend_desktop::decrypt(const uint8_t *key, std::size_t key_length, const uint8_t *nonce, std::size_t nonce_length, const uint8_t *aad, std::size_t aad_length, const uint8_t *ciphertext, std::size_t ciphertext_length, const uint8_t *tag, std::size_t tag_length, uint8_t *plaintext) {
    if (key_length != 32 || tag_length != 16) {
        return false;
      }

      EVP_CIPHER_CTX *context = EVP_CIPHER_CTX_new();
      if (context == nullptr) {
        return false;
      }

      bool success = false;
      int written = 0;
      int final_written = 0;

      do {
        if (EVP_DecryptInit_ex(
                context,
                EVP_aes_256_gcm(),
                nullptr,
                nullptr,
                nullptr) != 1) {
          break;
        }

        if (EVP_CIPHER_CTX_ctrl(
                context,
                EVP_CTRL_GCM_SET_IVLEN,
                static_cast<int>(nonce_length),
                nullptr) != 1) {
          break;
        }

        if (EVP_DecryptInit_ex(
                context,
                nullptr,
                nullptr,
                key,
                nonce) != 1) {
          break;
        }

        if (EVP_DecryptUpdate(
                context,
                nullptr,
                &written,
                aad,
                static_cast<int>(aad_length)) != 1) {
          break;
        }

        if (EVP_DecryptUpdate(
                context,
                plaintext,
                &written,
                ciphertext,
                static_cast<int>(ciphertext_length)) != 1) {
          break;
        }

        if (EVP_CIPHER_CTX_ctrl(
                context,
                EVP_CTRL_GCM_SET_TAG,
                static_cast<int>(tag_length),
                const_cast<uint8_t *>(tag)) != 1) {
          break;
        }

        if (EVP_DecryptFinal_ex(
                context,
                plaintext + written,
                &final_written) != 1) {
          break;
        }

        success = true;
      } while (false);

      EVP_CIPHER_CTX_free(context);
      return success;
}
