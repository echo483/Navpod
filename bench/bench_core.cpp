// Host microbenchmarks for NavPod zero-heap core pipeline stages.
// Builds with Google Benchmark when libbenchmark-dev is installed, or falls back
// to a zero-dependency std::chrono::steady_clock harness.

#include "core/dead_reckoning.hpp"
#include "core/mavlink_framer.hpp"
#include "core/mavlink_messages.hpp"
#include "core/ring_buffer.hpp"
#include "core/spoof_detector.hpp"
#include "core/types.hpp"

#include <chrono>
#include <cstdint>
#include <cstdio>

#if defined(NAVPOD_HAS_GOOGLE_BENCHMARK)
#include <benchmark/benchmark.h>
#endif

namespace {

using namespace navpod;

template <typename T>
inline void do_not_optimize(const T& val) noexcept {
#if defined(NAVPOD_HAS_GOOGLE_BENCHMARK)
    auto observed = val;
    benchmark::DoNotOptimize(observed);
#else
    asm volatile("" : : "r,m"(val) : "memory");
#endif
}

ImuSample make_imu(uint64_t t_us) noexcept {
    return ImuSample{t_us, 0.12f, -0.08f, -9.805f, 0.02f, -0.01f, 0.005f};
}

#if defined(NAVPOD_HAS_GOOGLE_BENCHMARK)

static void BM_SpscRingPushPop(benchmark::State& state) {
    SpscRingBuffer<ImuSample, 64> ring;
    const ImuSample in = make_imu(1000U);
    ImuSample out{};
    for (auto _ : state) {
        (void)ring.push(in);
        (void)ring.pop(out);
        do_not_optimize(out);
    }
}
BENCHMARK(BM_SpscRingPushPop);

static void BM_UartFrameRoundTrip(benchmark::State& state) {
    SpscRingBuffer<uint8_t, 1024> ring;
    uint8_t frame[40]{};
    uint8_t out[40]{};
    for (auto _ : state) {
        benchmark::DoNotOptimize(frame);
        (void)ring.try_push_all(frame);
        for (auto& byte : out) {
            (void)ring.pop(byte);
        }
        benchmark::DoNotOptimize(out);
    }
}
BENCHMARK(BM_UartFrameRoundTrip);

static void BM_DeadReckoningUpdateImu(benchmark::State& state) {
    DeadReckoning dr;
    uint64_t t = 5000U;
    for (auto _ : state) {
        auto imu = make_imu(t);
        benchmark::DoNotOptimize(imu);
        dr.update_imu(imu);
        t += 5000U;
        do_not_optimize(dr.estimate());
    }
}
BENCHMARK(BM_DeadReckoningUpdateImu);

static void BM_SpoofDetectorUpdate(benchmark::State& state) {
    SpoofDetector det;
    uint64_t t = 10'000U;
    for (auto _ : state) {
        GpsSample gps{t, 5.1f, -1.9f, 0.9f, 3U};
        FlowSample fl{t, 5.0f, -2.0f, 3.5f, 220U};
        // Keep the compiler from precomputing the residual for fixed inputs.
        benchmark::DoNotOptimize(gps);
        benchmark::DoNotOptimize(fl);
        const auto res = det.update(gps, fl, t);
        t += 10'000U;
        do_not_optimize(res);
    }
}
BENCHMARK(BM_SpoofDetectorUpdate);

static void BM_MavlinkV2EncodeAttitude(benchmark::State& state) {
    uint8_t buf[mav::kMaxFrameBytes]{};
    uint8_t seq = 0U;
    TxLinkStats tx{};
    const mav::MsgAttitude msg{1234U, 0.02f, -0.03f, 0.5f, 0.01f, -0.01f, 0.005f};
    for (auto _ : state) {
        const std::size_t n = mav::encode_attitude(buf, sizeof(buf), seq++, 1U, 191U, msg, &tx);
        benchmark::DoNotOptimize(buf);
        do_not_optimize(n);
    }
}
BENCHMARK(BM_MavlinkV2EncodeAttitude);

static void BM_MavlinkV2ParseGpsRawInt(benchmark::State& state) {
    uint8_t wire[mav::kMaxFrameBytes]{};
    TxLinkStats tx{};
    const mav::MsgGpsRawInt raw{1'000'000ULL, 340522000, -1182437000, 100000, 90U, 120U, 500U, 9000U, 3U, 12U};
    const std::size_t len = mav::encode_gps_raw_int(wire, sizeof(wire), 1U, 1U, 1U, raw, &tx);

    mav::Parser parser;
    mav::Frame frame{};
    for (auto _ : state) {
        bool ok = false;
        for (std::size_t i = 0U; i < len; ++i) {
            ok = parser.parse_byte(wire[i], frame);
        }
        benchmark::DoNotOptimize(frame);
        do_not_optimize(ok);
    }
}
BENCHMARK(BM_MavlinkV2ParseGpsRawInt);

#else

template <typename Fn>
void run_bench(const char* name, std::size_t iters, Fn&& fn) {
    for (std::size_t i = 0U; i < 1000U; ++i) {
        fn();
    }
    const auto t0 = std::chrono::steady_clock::now();
    for (std::size_t i = 0U; i < iters; ++i) {
        fn();
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double ns = static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()) /
        static_cast<double>(iters);
    std::printf("  %-32s %8.2f ns/op  (%zu iters)\n", name, ns, iters);
}
#endif
}  // namespace

#if defined(NAVPOD_HAS_GOOGLE_BENCHMARK)
BENCHMARK_MAIN();
#else
int main() {
    std::printf("NavPod core microbenchmarks (standalone fallback; install libbenchmark-dev for Google Benchmark):\n");
    SpscRingBuffer<ImuSample, 64> ring;
    const ImuSample in = make_imu(1000U);
    ImuSample out{};
    run_bench("SpscRingBuffer push+pop", 2'000'000U, [&]() {
        (void)ring.push(in);
        (void)ring.pop(out);
        do_not_optimize(out);
    });

    DeadReckoning dr;
    uint64_t t_dr = 5000U;
    run_bench("DeadReckoning::update_imu", 1'000'000U, [&]() {
        dr.update_imu(make_imu(t_dr));
        t_dr += 5000U;
        do_not_optimize(dr.estimate());
    });

    SpoofDetector det;
    uint64_t t_sp = 10'000U;
    run_bench("SpoofDetector::update", 2'000'000U, [&]() {
        const GpsSample gps{t_sp, 5.1f, -1.9f, 0.9f, 3U};
        const FlowSample fl{t_sp, 5.0f, -2.0f, 3.5f, 220U};
        const auto res = det.update(gps, fl, t_sp);
        t_sp += 10'000U;
        do_not_optimize(res);
    });

    uint8_t buf[mav::kMaxFrameBytes]{};
    uint8_t seq = 0U;
    TxLinkStats tx{};
    const mav::MsgAttitude msg{1234U, 0.02f, -0.03f, 0.5f, 0.01f, -0.01f, 0.005f};
    run_bench("MAVLink v2 encode_attitude", 1'000'000U, [&]() {
        const std::size_t n = mav::encode_attitude(buf, sizeof(buf), seq++, 1U, 191U, msg, &tx);
        do_not_optimize(n);
    });
    return 0;
}
#endif
