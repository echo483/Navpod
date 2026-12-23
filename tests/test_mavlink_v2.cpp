#include "core/dead_reckoning.hpp"
#include "core/mavlink_messages.hpp"
#include "core/metrics.hpp"
#include "core/ring_buffer.hpp"
#include "core/spoof_detector.hpp"
#include "core/types.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

using namespace navpod;
using namespace navpod::mav;

namespace {

void print_hex_line(const char* label, const uint8_t* data, std::size_t n) {
    std::printf("%s ", label);
    for (std::size_t i = 0U; i < n; ++i) {
        std::printf("%02X", data[i]);
    }
    std::printf("\n");
}

bool feed_all(Parser& parser, const uint8_t* bytes, std::size_t n, Frame& out) {
    bool got = false;
    for (std::size_t i = 0U; i < n; ++i) {
        if (parser.parse_byte(bytes[i], out)) {
            got = true;
        }
    }
    return got;
}

// Test 1: Byte-exact MAVLink v2 fixtures (HEARTBEAT + ATTITUDE from MAVLink spec / pymavlink)
void test_spec_vectors_and_roundtrip() {
    uint8_t buf[kMaxFrameBytes]{};

    // Spec fixture 1: HEARTBEAT (21 B exact)
    const MsgHeartbeat hb{0U, 2U, 3U, 1U, 4U, 3U};
    const std::size_t hb_n = encode_heartbeat(buf, sizeof(buf), 0U, 1U, 1U, hb);
    const uint8_t kExpectedHb[21] = {
        0xFD, 0x09, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x02, 0x03, 0x01, 0x04, 0x03, 0xF1, 0xCB,
    };
    assert(hb_n == sizeof(kExpectedHb));
    assert(std::memcmp(buf, kExpectedHb, sizeof(kExpectedHb)) == 0);

    // Spec fixture 2: ATTITUDE with zero trailing rates -> MAVLink v2 trims trailing zeros!
    // time_boot_ms=1234, roll=0.05, pitch=-0.1, yaw=1.57, speeds=0 -> trimmed payload is 16 B (28 B total)
    const MsgAttitude att{1234U, 0.05f, -0.1f, 1.57f, 0.0f, 0.0f, 0.0f};
    const std::size_t att_n = encode_attitude(buf, sizeof(buf), 1U, 1U, 1U, att);
    assert(att_n == 12U + 16U);  // 12 trailing zero bytes trimmed!

    Parser parser;
    Frame rx{};
    assert(feed_all(parser, buf, att_n, rx));
    assert(rx.msgid == kMsgAttitude);
    assert(rx.len == 16U);

    MsgAttitude dec{};
    assert(decode_attitude(rx, dec));
    assert(dec.time_boot_ms == 1234U);
    assert(std::fabs(dec.roll - 0.05f) < 1.0e-6f);
    assert(std::fabs(dec.pitch - (-0.1f)) < 1.0e-6f);
    assert(std::fabs(dec.yaw - 1.57f) < 1.0e-6f);
    assert(dec.rollspeed == 0.0f);
    assert(dec.pitchspeed == 0.0f);
    assert(dec.yawspeed == 0.0f);

    // Also parse an UN-trimmed 40-byte ATTITUDE frame (e.g., sender did not trim)
    const uint8_t kUntrimmedAtt[40] = {
        0xFD, 0x1C, 0x00, 0x00, 0x01, 0x01, 0x01, 0x1E, 0x00, 0x00,
        0xD2, 0x04, 0x00, 0x00, 0xCD, 0xCC, 0x4C, 0x3D, 0xCD, 0xCC,
        0xCC, 0xBD, 0xC3, 0xF5, 0xC8, 0x3F, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46, 0x01,
    };
    parser.reset();
    assert(feed_all(parser, kUntrimmedAtt, sizeof(kUntrimmedAtt), rx));
    assert(decode_attitude(rx, dec));
    assert(dec.time_boot_ms == 1234U);
    assert(std::fabs(dec.yaw - 1.57f) < 1.0e-6f);

    std::printf("  [PASS] spec fixtures + v2 trailing-zero truncation/zero-padding\n");
}

// Test 2: Adversarial corruption, bit-flips, garbage prefix, unknown msgid pass-through,
// signed frame skip, and stream resync.
void test_adversarial_resync_and_crc() {
    uint8_t valid_cmd[kMaxFrameBytes]{};
    const std::size_t cmd_n = encode_set_ekf_source_set(
        valid_cmd, sizeof(valid_cmd), 10U, 1U, 191U, 1U, 1U, 2U);
    assert(cmd_n > 0U);

    // Corrupt every single byte position of a copy and verify 100% rejection
    for (std::size_t flip_idx = 1U; flip_idx < cmd_n; ++flip_idx) {
        uint8_t bad[kMaxFrameBytes]{};
        std::memcpy(bad, valid_cmd, cmd_n);
        bad[flip_idx] ^= 0x01U;

        Parser p;
        Frame rx{};
        const bool ok = feed_all(p, bad, cmd_n, rx);
        assert(!ok);
    }

    // Stream torture:
    //  [garbage] + [unknown msgid 253 frame with 0xFD inside payload] + [signed HEARTBEAT] + [valid COMMAND_LONG]
    Parser p;
    Frame rx{};

    // 1. Random garbage bytes (not starting with 0xFD)
    const uint8_t junk[] = {0x00, 0xAA, 0x55, 0x12, 0x34, 0xFE, 0x09};
    assert(!feed_all(p, junk, sizeof(junk), rx));

    // 2. Unknown message (e.g. DEBUG_VECT msgid=250, len=4 containing 0xFD inside payload!)
    const uint8_t unknown_msg[] = {
        0xFD, 0x04, 0x00, 0x00, 0x08, 0x01, 0x01, 0xFA, 0x00, 0x00,
        0xFD, 0x41, 0x42, 0x43, 0x11, 0x22,
    };
    assert(!feed_all(p, unknown_msg, sizeof(unknown_msg), rx));
    assert(p.stats().unknown_msgids == 1U);
    assert(p.stats().crc_errors == 0U);

    // 3. Valid COMMAND_LONG right after unknown message must decode cleanly
    assert(feed_all(p, valid_cmd, cmd_n, rx));
    MsgCommandLong dec{};
    assert(decode_command_long(rx, dec));
    assert(dec.command == kCmdSetEkfSourceSet);
    assert(dec.param1 == 2.0f);
    assert(dec.target_system == 1U);
    assert(dec.target_component == 1U);
    assert(dec.confirmation == 0U);  // restored from trailing-zero truncation!

    // 4. Signed frame (incompat_flags = 0x01 + 13 trailing signature bytes) must parse & stay synced
    uint8_t signed_hb[kMaxFrameBytes]{};
    const MsgHeartbeat hb{0U, 2U, 3U, 1U, 4U, 3U};
    uint8_t raw_hb[kMaxFrameBytes]{};
    const std::size_t raw_n = encode_heartbeat(raw_hb, sizeof(raw_hb), 11U, 1U, 191U, hb);
    std::memcpy(signed_hb, raw_hb, raw_n);
    signed_hb[2] = kIncompatFlagSigned;
    // Recompute CRC with incompat_flags=0x01
    uint16_t crc = kX25InitCrc;
    for (std::size_t i = 1U; i < raw_n - 2U; ++i) {
        crc_accumulate(signed_hb[i], crc);
    }
    crc_accumulate(lookup_meta(kMsgHeartbeat).crc_extra, crc);
    signed_hb[raw_n - 2U] = static_cast<uint8_t>(crc & 0xFFU);
    signed_hb[raw_n - 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
    // Append 13 signature bytes (including decoy 0xFD inside signature!)
    for (std::size_t s = 0U; s < kSignatureBytes; ++s) {
        signed_hb[raw_n + s] = (s == 3U) ? 0xFDU : static_cast<uint8_t>(0xA0U + s);
    }

    assert(feed_all(p, signed_hb, raw_n + kSignatureBytes, rx));
    assert(rx.msgid == kMsgHeartbeat);
    assert(p.stats().rx_frames == 2U);
    assert(p.stats().seq_drops == 0U);  // seq 10 -> 11 cleanly!

    std::printf("  [PASS] adversarial bit-flip rejection (%zu/%zu byte positions), unknown msgid skip, signed frame sync\n",
                cmd_n - 1U, cmd_n - 1U);
}

// Test 3: Sequence wraparound (254 -> 255 -> 0 -> 1) and packet-drop counting
// A partial ATTITUDE immediately followed by a valid ATTITUDE, no idle gap.
void test_truncated_prefix() {
    Parser p;
    Frame out{};
    uint8_t a[kMaxFrameBytes]{}, b[kMaxFrameBytes]{};
    const MsgAttitude att{1234U, 0.05f, -0.1f, 1.57f, 0.1f, 0.2f, 0.3f};
    const auto n = encode_attitude(a, sizeof(a), 41U, 1U, 1U, att);
    assert(n == 40U && encode_attitude(b, sizeof(b), 42U, 1U, 1U, att) == n);
    for (std::size_t cut = 10; cut < n; ++cut) {
        p.reset();
        assert(!feed_all(p, a, cut, out));
        assert(feed_all(p, b, n, out) && out.seq == 42U);
        assert(p.stats().rx_frames == 1U && p.stats().rx_bytes == cut + n);
        assert(p.stats().resync_frames == 1U);
        assert(p.stats().crc_errors == 1U);
    }
    // A corrupt payload or CRC may itself end in a false start. Follow it
    // immediately with a good frame, including sequence 253 (a legal FD).
    const MsgAttitude integral{123U, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
    assert(encode_attitude(a, sizeof(a), 0U, 1U, 1U, integral) == n);
    assert(encode_attitude(b, sizeof(b), 253U, 1U, 1U, integral) == n);
    for (std::size_t i = kHeaderBytes; i < n; ++i) {
        p.reset();
        const auto saved = a[i];
        a[i] = kStxV2;
        assert(!feed_all(p, a, n, out));
        a[i] = saved;
        assert(feed_all(p, b, n, out) && out.seq == 253U);
        assert(p.stats().rx_frames == 1U);
    }
    // A valid envelope wins even with a complete frame in its payload.
    uint8_t envelope[kMaxFrameBytes]{};
    const auto len = encode_frame(envelope, sizeof(envelope), kMsgStatusText,
                                  253U, 1U, 1U, b, static_cast<uint8_t>(n));
    p.reset();
    assert(feed_all(p, envelope, len, out) && out.msgid == kMsgStatusText);
    assert(p.stats().resync_frames == 0U);
    assert(p.stats().rx_frames == 1U);
    // Failed outer CRC must not publish an embedded, already complete frame.
    envelope[len - 1] ^= 1U;
    p.reset();
    assert(!feed_all(p, envelope, len, out));
    assert(feed_all(p, b, n, out) && out.seq == 253U);
    assert(p.stats().rx_frames == 1U);
}

void test_sequence_tracking_and_wrap() {
    Parser p;
    Frame rx{};
    uint8_t buf[kMaxFrameBytes]{};
    const MsgHeartbeat hb{0U, 2U, 3U, 1U, 4U, 3U};

    const uint8_t seqs[] = {254U, 255U, 0U, 1U, 4U, 5U};  // drop seq 2, 3 -> 2 drops
    for (uint8_t s : seqs) {
        const std::size_t n = encode_heartbeat(buf, sizeof(buf), s, 1U, 1U, hb);
        assert(feed_all(p, buf, n, rx));
    }
    assert(p.stats().rx_frames == 6U);
    assert(p.stats().seq_drops == 2U);
    assert(p.stats().crc_errors == 0U);

    std::printf("  [PASS] 8-bit sequence wrap (254->255->0->1) + loss counter (drops=%u)\n",
                p.stats().seq_drops);
}

// Test 4: Full NavPod Closed-Loop Integration over Wire Bytes + SpscRingBuffer!
//   ArduPilot wire stream -> SpscRingBuffer<uint8_t> -> Parser -> DeadReckoning -> SpoofDetector
//   -> emits MAV_CMD_SET_EKF_SOURCE_SET(2) -> verifies ArduPilot COMMAND_ACK(ACCEPTED)
void test_full_navpod_wire_pipeline() {
    SpscRingBuffer<uint8_t, 2048> uart_rx_ring;
    Parser fc_parser;
    Parser navpod_parser;
    DeadReckoning dr;
    SpoofDetector spoof;

    uint8_t tx_buf[kMaxFrameBytes]{};
    uint8_t fc_seq = 0U;
    uint8_t nav_seq = 0U;
    bool switched_ekf = false;
    bool got_ack = false;

    // Simulate 15 ticks @ 100 Hz:
    //   ticks 0..4:  honest cruise North at 4.0 m/s
    //   ticks 5..14: GPS spoofed to 10.0 m/s East while optical flow still sees 4.0 m/s North
    for (uint32_t tick = 0U; tick < 15U; ++tick) {
        const uint64_t t_us = static_cast<uint64_t>(tick + 1U) * 10'000U;
        const bool spoofed = (tick >= 5U);

        // 1. Flight controller transmits OPTICAL_FLOW_RAD + GPS_RAW_INT over wire into UART RX ring
        const MsgOpticalFlowRad flow_msg{
            t_us,
            10'000U,       // 10 ms integration window
            0.0f,          // vy = 0 -> flow_x = 0
            0.01f,         // vx = 4 m/s @ h=4 m -> rate = 1.0 rad/s -> integrated_y = 0.01 rad
            0.0f, 0.0f, 0.0f,
            0U,
            4.0f,          // 4.0 m ToF range
            2500,          // 25.00 C
            0U,
            230U,          // high texture quality
        };
        const std::size_t fn = encode_optical_flow_rad(tx_buf, sizeof(tx_buf), fc_seq++, 1U, 1U, flow_msg);
        for (std::size_t i = 0U; i < fn; ++i) {
            assert(uart_rx_ring.push(tx_buf[i]));
        }

        const MsgGpsRawInt gps_msg{
            t_us,
            340522350, -1182436830, 100'000,
            90U, 120U,
            static_cast<uint16_t>(spoofed ? 1000U : 400U),  // cm/s: 10 m/s spoofed vs 4 m/s honest
            static_cast<uint16_t>(spoofed ? 9000U : 0U),    // cdeg: East (90 deg) vs North (0 deg)
            3U, 12U,
        };
        const std::size_t gn = encode_gps_raw_int(tx_buf, sizeof(tx_buf), fc_seq++, 1U, 1U, gps_msg);
        for (std::size_t i = 0U; i < gn; ++i) {
            assert(uart_rx_ring.push(tx_buf[i]));
        }

        // 2. NavTask drains SpscRingBuffer byte-by-byte through MavlinkParser
        dr.update_imu(ImuSample{t_us, 0.0f, 0.0f, -9.80665f, 0.0f, 0.0f, 0.0f});
        uint8_t byte = 0U;
        Frame rx{};
        NavEstimate latest_est{};
        bool have_flow = false;
        GpsSample latest_gps{};
        bool have_gps = false;

        while (uart_rx_ring.pop(byte)) {
            if (!navpod_parser.parse_byte(byte, rx)) {
                continue;
            }
            if (rx.msgid == kMsgOpticalFlowRad) {
                MsgOpticalFlowRad dec_flow{};
                assert(decode_optical_flow_rad(rx, dec_flow));
                latest_est = dr.update_flow(to_raw_flow_sample(dec_flow));
                have_flow = true;
            } else if (rx.msgid == kMsgGpsRawInt) {
                MsgGpsRawInt dec_gps{};
                assert(decode_gps_raw_int(rx, dec_gps));
                latest_gps = to_gps_sample(dec_gps);
                have_gps = true;
            }
        }
        assert(have_flow && have_gps);
        assert(latest_est.valid == 1U);

        // 3. Run Chi-Squared SpoofDetector and command EKF3 switch on GpsDenied transition
        const EwTelemetry ew = spoof.update(latest_gps, to_flow_sample(latest_est), t_us);
        if (!spoofed) {
            assert(ew.state == EwState::Nominal);
        }
        if (ew.state == EwState::GpsDenied && !switched_ekf) {
            switched_ekf = true;
            const std::size_t cmd_len = encode_set_ekf_source_set(
                tx_buf, sizeof(tx_buf), nav_seq++, 1U, 191U, 1U, 1U, 2U);
            assert(cmd_len > 0U);

            // Flight controller receives command & sends COMMAND_ACK(ACCEPTED)
            Frame fc_rx{};
            assert(feed_all(fc_parser, tx_buf, cmd_len, fc_rx));
            MsgCommandLong cmd{};
            assert(decode_command_long(fc_rx, cmd));
            assert(cmd.command == kCmdSetEkfSourceSet);
            assert(cmd.param1 == 2.0f);

            const MsgCommandAck ack{kCmdSetEkfSourceSet, kMavResultAccepted, 0U, 0, 1U, 191U};
            const std::size_t ack_len = encode_command_ack(
                tx_buf, sizeof(tx_buf), fc_seq++, 1U, 1U, ack);
            Frame ack_rx{};
            assert(feed_all(navpod_parser, tx_buf, ack_len, ack_rx));
            MsgCommandAck dec_ack{};
            assert(decode_command_ack(ack_rx, dec_ack));
            assert(dec_ack.command == kCmdSetEkfSourceSet);
            assert(dec_ack.result == kMavResultAccepted);
            got_ack = true;
        }
    }

    assert(switched_ekf && got_ack);
    assert(uart_rx_ring.overruns() == 0U);
    assert(navpod_parser.stats().crc_errors == 0U);
    assert(navpod_parser.stats().seq_drops == 0U);

    std::printf(
        "  [PASS] full wire pipeline (RingBuf -> Parser -> DR -> Spoof -> EKF3 SRC2 cmd -> ACK): "
        "frames=%u, crc_err=%u, seq_drops=%u, overruns=%u\n",
        navpod_parser.stats().rx_frames,
        navpod_parser.stats().crc_errors,
        navpod_parser.stats().seq_drops,
        uart_rx_ring.overruns());
}

void dump_hex_for_pymavlink_gate() {
    uint8_t buf[kMaxFrameBytes]{};
    std::size_t n = 0U;

    n = encode_heartbeat(buf, sizeof(buf), 0U, 1U, 191U,
                         MsgHeartbeat{0U, kMavTypeOnboardController, kMavAutopilotInvalid, 0U, kMavStateActive, kMavlinkVersion});
    print_hex_line("HEARTBEAT", buf, n);

    n = encode_attitude(buf, sizeof(buf), 1U, 1U, 1U,
                        MsgAttitude{1234U, 0.05f, -0.1f, 1.57f, 0.01f, -0.02f, 0.0f});
    print_hex_line("ATTITUDE", buf, n);

    n = encode_set_ekf_source_set(buf, sizeof(buf), 2U, 1U, 191U, 1U, 1U, 2U);
    print_hex_line("COMMAND_LONG_EKF2", buf, n);

    n = encode_set_message_interval(buf, sizeof(buf), 3U, 1U, 191U, 1U, 1U, kMsgOpticalFlowRad, 20000.0f);
    print_hex_line("COMMAND_LONG_RATE", buf, n);

    n = encode_named_value_float(buf, sizeof(buf), 4U, 1U, 191U, 5000U, "nis_d2", 24.75f);
    print_hex_line("NAMED_VALUE_FLOAT", buf, n);

    n = encode_gps_raw_int(buf, sizeof(buf), 5U, 1U, 1U,
                           MsgGpsRawInt{123456789ULL, 340522350, -1182436830, 85000, 95U, 130U, 512U, 9000U, 3U, 11U});
    print_hex_line("GPS_RAW_INT", buf, n);

    n = encode_optical_flow_rad(buf, sizeof(buf), 6U, 1U, 1U,
                                MsgOpticalFlowRad{987654321ULL, 10000U, -0.005f, 0.012f, 0.001f, -0.002f, 0.0f, 500U, 4.25f, 2400, 0U, 215U});
    print_hex_line("OPTICAL_FLOW_RAD", buf, n);

    n = encode_command_ack(buf, sizeof(buf), 7U, 1U, 1U,
                           MsgCommandAck{kCmdSetEkfSourceSet, kMavResultAccepted, 0U, 0, 1U, 191U});
    print_hex_line("COMMAND_ACK", buf, n);
}

}  // namespace

int main(int argc, char** argv) {
    // Replay the host-to-board byte stream, independent of UART timing and queues.
    const bool emit = argc == 2 && std::strcmp(argv[1], "--accepted") == 0;
    if (emit || (argc == 2 && std::strcmp(argv[1], "--replay") == 0)) {
        Parser parser;
        Frame frame{};
        for (int c = std::getchar(); c != EOF; c = std::getchar()) {
            if (parser.parse_byte(static_cast<uint8_t>(c), frame) && emit) {
                uint8_t encoded[kMaxFrameBytes]{};
                const auto n = encode_frame(encoded, sizeof(encoded), frame.msgid, frame.seq,
                                            frame.sysid, frame.compid, frame.payload.data(), frame.len);
                if (!n || std::fwrite(encoded, 1U, n, stdout) != n) return 1;
            }
        }
        if (emit) return std::ferror(stdin) ? 1 : 0;
        const auto& s = parser.stats();
        std::printf("{\"accepted\":%u,\"crc_errors\":%u,\"incompat\":%u,\"resync\":%u}\n",
                    s.rx_frames, s.crc_errors, s.incompat_drops, s.resync_frames);
        return std::ferror(stdin) ? 1 : 0;
    }
    if (argc == 2 && std::strcmp(argv[1], "--dump-hex") == 0) {
        dump_hex_for_pymavlink_gate();
        return 0;
    }

    std::printf("Running test_mavlink_v2:\n");
    test_spec_vectors_and_roundtrip();
    test_adversarial_resync_and_crc();
    test_truncated_prefix();
    test_sequence_tracking_and_wrap();
    test_full_navpod_wire_pipeline();
    std::printf("test_mavlink_v2: all 5 tests passed\n");
    return 0;
}
