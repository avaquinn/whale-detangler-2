#pragma once

#include "../../encryption/encrypted_log.h"

#include <array>
#include <cstddef>
#include <cstdint>

class simulated_fram_sequence_store final : public sequence_store {
public:
    struct slot {
        bool valid = false;
        uint64_t generation = 0;
        uint64_t next_sequence = 0;
    };

    struct storage {
        std::array<slot, 2> slots{};
    };

    explicit simulated_fram_sequence_store(storage &persistent_storage)
        : persistent_storage_(persistent_storage) {}

    bool reserve_next_sequence(uint64_t &sequence) override {
        const int current_index = newest_valid_slot();

        if (current_index < 0) {
            persistent_storage_.slots[0] = {
                true,
                1,
                1
            };

            sequence = 0;
            return true;
        }

        const int other_index =
            current_index == 0 ? 1 : 0;

        const slot &current =
            persistent_storage_.slots[current_index];

        if (current.generation > 1 &&
            !persistent_storage_.slots[other_index].valid) {
            return false;
        }

        sequence = current.next_sequence;

        persistent_storage_.slots[other_index] = {
            true,
            current.generation + 1,
            current.next_sequence + 1
        };

        return true;
    }

    void corrupt_slot(std::size_t index) {
        if (index < persistent_storage_.slots.size()) {
            persistent_storage_.slots[index].valid = false;
        }
    }

    void reset() {
        persistent_storage_.slots = {};
    }

private:
    int newest_valid_slot() const {
        int newest_index = -1;

        for (int index = 0; index < 2; ++index) {
            const slot &candidate =
                persistent_storage_.slots[index];

            if (!candidate.valid) {
                continue;
            }

            if (newest_index < 0 ||
                candidate.generation >
                    persistent_storage_.slots[newest_index].generation) {
                newest_index = index;
            }
        }

        return newest_index;
    }

    storage &persistent_storage_;
};
