#include "core/ring_buffer.hpp"
#include "core/types.hpp"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <thread>

using navpod::ImuSample;
using navpod::SpscRingBuffer;

static ImuSample make_sample(uint64_t ts_us) noexcept {
    return ImuSample{ts_us, 0.1f, -0.2f, 9.81f, 0.01f, -0.02f, 0.03f};
}

static void test_producer_depth() {
    SpscRingBuffer<uint8_t, 4> rb;
    uint8_t b{};
    for (unsigned round = 0; round < 8U; ++round) {
        assert(rb.push_depth(1) == 1U && rb.push_depth(2) == 2U);
        assert(rb.pop(b) && b == 1U);
        assert(rb.push_depth(3) == 2U && rb.push_depth(4) == rb.capacity());
        assert(rb.push_depth(5) == 0U && rb.overruns() == round + 1U);
        for (uint8_t expected = 2U; expected <= 4U; ++expected) {
            assert(rb.pop(b) && b == expected);
        }
        assert(rb.empty());
    }
}

static void test_initial_state() {
    SpscRingBuffer<ImuSample, 4> rb;
    assert(rb.empty());
    assert(!rb.full());
    assert(rb.size() == 0U);
    assert(rb.capacity() == 3U);
    assert(rb.overruns() == 0U);
}

static void test_full_and_overruns() {
    SpscRingBuffer<ImuSample, 4> rb;
    assert(rb.push(make_sample(0U)));
    assert(rb.push(make_sample(1000U)));
    assert(rb.push(make_sample(2000U)));
    assert(rb.full());
    assert(rb.size() == 3U);
    assert(rb.overruns() == 0U);

    assert(!rb.push(make_sample(3000U)));
    assert(!rb.push(make_sample(4000U)));
    assert(rb.overruns() == 2U);
    assert(rb.size() == 3U);
}

static void test_fifo_and_empty_pop() {
    SpscRingBuffer<ImuSample, 4> rb;
    assert(rb.push(make_sample(10U)));
    assert(rb.push(make_sample(20U)));
    assert(rb.push(make_sample(30U)));

    ImuSample out{};
    assert(rb.pop(out) && out.timestamp_us == 10U);
    assert(rb.pop(out) && out.timestamp_us == 20U);
    assert(rb.pop(out) && out.timestamp_us == 30U);
    assert(rb.empty());

    const ImuSample sentinel = make_sample(999U);
    out = sentinel;
    assert(!rb.pop(out));
    assert(out.timestamp_us == sentinel.timestamp_us);
}

static void test_wraparound() {
    SpscRingBuffer<ImuSample, 4> rb;
    ImuSample out{};

    for (uint64_t cycle = 0U; cycle < 16U; ++cycle) {
        const uint64_t base = cycle * 10U;
        assert(rb.push(make_sample(base + 1U)));
        assert(rb.push(make_sample(base + 2U)));
        assert(rb.size() == 2U);

        assert(rb.pop(out) && out.timestamp_us == base + 1U);
        assert(rb.push(make_sample(base + 3U)));
        assert(rb.push(make_sample(base + 4U)));
        assert(rb.full());

        assert(rb.pop(out) && out.timestamp_us == base + 2U);
        assert(rb.pop(out) && out.timestamp_us == base + 3U);
        assert(rb.pop(out) && out.timestamp_us == base + 4U);
        assert(rb.empty());
    }
    assert(rb.overruns() == 0U);
}

static void test_concurrent_spsc() {
    static constexpr uint64_t kCount = 500'000U;
    static SpscRingBuffer<ImuSample, 1024> rb;

    std::thread producer([&]() {
        for (uint64_t i = 0U; i < kCount; ++i) {
            const ImuSample s = make_sample(i);
            while (!rb.push(s)) {
                std::this_thread::yield();
            }
        }
    });

    std::thread consumer([&]() {
        ImuSample out{};
        for (uint64_t expected = 0U; expected < kCount; ++expected) {
            while (!rb.pop(out)) {
                std::this_thread::yield();
            }
            assert(out.timestamp_us == expected);
        }
    });

    producer.join();
    consumer.join();
    assert(rb.empty());
}

static void test_frame_publication() {
    SpscRingBuffer<uint8_t, 8> rb;
    const uint8_t a[]{1, 2, 3, 4, 5};
    const uint8_t b[]{6, 7, 8, 9};
    const uint8_t oversized[8]{};
    assert(rb.try_push_all({}));
    assert(!rb.try_push_all(oversized) && rb.empty());
    assert(rb.try_push_all(a));
    assert(!rb.try_push_all(b) && rb.size() == 5U);
    assert(rb.overruns() == 2U);
    uint8_t byte{};
    assert(rb.pop(byte) && byte == 1U);
    assert(rb.pop(byte) && byte == 2U);
    assert(rb.try_push_all(b) && rb.full());  // wraps, exactly fits
    for (uint8_t expected = 3U; expected <= 9U; ++expected) {
        assert(rb.pop(byte) && byte == expected);
    }
    assert(rb.empty());
}

static void test_concurrent_batches() {
    SpscRingBuffer<uint32_t, 16> rb;
    constexpr uint32_t count = 90'000U;
    std::thread producer([&]() {
        for (uint32_t i = 0U; i < count; i += 3U) {
            const uint32_t batch[]{i, i + 1U, i + 2U};
            while (!rb.try_push_all(batch)) {
                std::this_thread::yield();
            }
        }
    });
    for (uint32_t i = 0U; i < count; ++i) {
        uint32_t value{};
        while (!rb.pop(value)) {
            std::this_thread::yield();
        }
        assert(value == i);
        // Seeing the first item guarantees the rest of its batch is published.
        if (i % 3U == 0U) {
            assert(rb.size() >= 2U);
        }
    }
    producer.join();
    assert(rb.empty());
}

int main() {
    test_concurrent_batches();
    test_frame_publication();
    test_producer_depth();
    test_initial_state();
    test_full_and_overruns();
    test_fifo_and_empty_pop();
    test_wraparound();
    test_concurrent_spsc();
    std::printf("test_ring_buffer: all 8 tests passed\n");
    return 0;
}
