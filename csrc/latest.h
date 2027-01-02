#pragma once

// The newest value of something one thread writes and others read (the loop's state, its
// health, its cycle statistics), without a lock.
//
// There are SLOTS copies. The writer fills the one after the newest and then names it the
// newest, so a reader never looks at a copy that is being written, whatever the writer does
// meanwhile: it may be in the middle of the next one, preempted there, or gone. Before, there
// was one copy and a reader gave up after 100 looks at a writer at work and returned zeros. A
// state code of 0 is "switched off", so that ended a teleoperation with a healthy arm.
//
// The writer never waits for a reader. A reader copies again only if the writer finished
// SLOTS - 1 more values during its copy (28 ms at 250 Hz, for a copy of less than a
// microsecond), so it always comes to a whole value.
//
// Copies are made of atomic words with the fences that C++ asks for, so this also holds on
// ARM (a Jetson), where plain reads and writes may be seen in another order.

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace trlc {

template <typename T, size_t SLOTS = 8>
class Latest {
    static_assert(std::is_trivially_copyable<T>::value, "a value is copied as bytes");
    static_assert(SLOTS >= 3, "the writer needs a slot that is neither the newest nor read");

public:
    // Until the first publish() a reader gets T{}.
    Latest() { store(slots_[0], T{}); }

    // One thread at a time.
    void publish(const T& value) {
        const uint64_t next = newest_.load(std::memory_order_relaxed) + 1;
        // Whoever sees a word written below also sees that next - 1 was the newest by then.
        std::atomic_thread_fence(std::memory_order_release);
        store(slots_[next % SLOTS], value);
        newest_.store(next, std::memory_order_release);
    }

    // Any thread.
    T read() const {
        return read([](size_t) {});
    }

    // For the tests: after_word(i) is called after word i was copied, to publish in the
    // middle of a copy.
    template <typename AfterWord>
    T read(AfterWord&& after_word) const {
        std::array<uint64_t, WORDS> words;
        uint64_t n;
        do {
            n = newest_.load(std::memory_order_acquire);
            const Slot& slot = slots_[n % SLOTS];
            for (size_t i = 0; i < WORDS; ++i) {
                words[i] = slot[i].load(std::memory_order_relaxed);
                after_word(i);
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            // The writer comes back to this slot once n + SLOTS - 1 is the newest.
        } while (newest_.load(std::memory_order_relaxed) - n >= SLOTS - 1);
        T value;
        std::memcpy(&value, words.data(), sizeof(T));
        return value;
    }

private:
    static constexpr size_t WORDS = (sizeof(T) + sizeof(uint64_t) - 1) / sizeof(uint64_t);
    using Slot = std::array<std::atomic<uint64_t>, WORDS>;

    static void store(Slot& slot, const T& value) {
        std::array<uint64_t, WORDS> words = {};
        std::memcpy(words.data(), &value, sizeof(T));
        for (size_t i = 0; i < WORDS; ++i) slot[i].store(words[i], std::memory_order_relaxed);
    }

    alignas(64) std::array<Slot, SLOTS> slots_;
    alignas(64) std::atomic<uint64_t> newest_{0};
};

} // namespace trlc
