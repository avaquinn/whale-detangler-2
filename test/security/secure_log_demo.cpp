#include "../../encryption/crypto_backend_desktop.h"
#include "../../encryption/encrypted_log.h"

#include <array>
#include <cstdint>
#include <iomanip>
#include <iostream>

class demo_sequence_store final : public sequence_store {
public:
    bool reserve_next_sequence(uint64_t &sequence) override {
        sequence = next_sequence++;
        return true;
    }

private:
    uint64_t next_sequence = 0;
};

static void print_hex(
    const char *label,
    const uint8_t *data,
    size_t length) {
    std::cout << label << ": ";

    for (size_t index = 0; index < length; ++index) {
        std::cout
            << std::hex
            << std::setw(2)
            << std::setfill('0')
            << static_cast<unsigned>(data[index]);
    }

    std::cout << std::dec << '\n';
}

int main() {
    crypto_backend_desktop crypto;
    demo_sequence_store sequence_store;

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

    const char telemetry[] =
        R"({"state":"SAFE_IDLE","phase":"SURFACE","battery_mv":3700})";

    encrypted_log_record record{};

    if (!log.encrypt_record(
            1,
            123456,
            reinterpret_cast<const uint8_t *>(telemetry),
            sizeof(telemetry) - 1,
            record)) {
        std::cerr << "encryption failed\n";
        return 1;
    }

    std::cout << "Encrypted record created\n";
    std::cout << "format version: "
              << static_cast<unsigned>(record.format_version)
              << '\n';
    std::cout << "key generation: "
              << static_cast<unsigned>(record.key_generation)
              << '\n';
    std::cout << "sequence: "
              << record.sequence
              << '\n';
    std::cout << "timestamp: "
              << record.timestamp_ms
              << '\n';
    std::cout << "ciphertext length: "
              << record.ciphertext_length
              << '\n';

    print_hex("nonce", record.nonce, sizeof(record.nonce));
    print_hex(
        "ciphertext",
        record.ciphertext,
        record.ciphertext_length);
    print_hex("tag", record.tag, sizeof(record.tag));

    std::array<uint8_t, MAX_PAYLOAD_BYTES> decrypted{};
    uint16_t decrypted_length = 0;

    if (!log.decrypt_record(
            record,
            decrypted.data(),
            decrypted.size(),
            decrypted_length)) {
        std::cerr << "decryption failed\n";
        return 1;
    }

    std::cout << "Decrypted record:\n";
    std::cout.write(
        reinterpret_cast<const char *>(decrypted.data()),
        decrypted_length);
    std::cout << "\n";

    // Demonstrate tamper detection.
    record.ciphertext[0] ^= 0x01;

    decrypted_length = 0;

    if (log.decrypt_record(
            record,
            decrypted.data(),
            decrypted.size(),
            decrypted_length)) {
        std::cerr << "ERROR: tampered record was accepted\n";
        return 1;
    }

    std::cout << "Tampered record rejected successfully\n";
    return 0;
}
