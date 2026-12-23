#pragma once

#include "core/metrics.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace navpod::mav {

// ============================================================================
// MAVLink v2 Wire Constants & Schema Registry (ArduPilot ardupilotmega v2.0)
// ============================================================================
inline constexpr uint8_t kStxV2 = 0xFDU;
inline constexpr std::size_t kHeaderBytes = 10U;
inline constexpr std::size_t kCrcBytes = 2U;
inline constexpr std::size_t kSignatureBytes = 13U;
inline constexpr std::size_t kMaxPayloadBytes = 255U;
inline constexpr std::size_t kMaxFrameBytes =
    kHeaderBytes + kMaxPayloadBytes + kCrcBytes + kSignatureBytes;  // 280 B

inline constexpr uint8_t kIncompatFlagSigned = 0x01U;
inline constexpr uint16_t kX25InitCrc = 0xFFFFU;

inline constexpr uint32_t kMsgHeartbeat = 0U;
inline constexpr uint32_t kMsgGpsRawInt = 24U;
inline constexpr uint32_t kMsgAttitude = 30U;
inline constexpr uint32_t kMsgGlobalPositionInt = 33U;
inline constexpr uint32_t kMsgCommandLong = 76U;
inline constexpr uint32_t kMsgCommandAck = 77U;
inline constexpr uint32_t kMsgOpticalFlow = 100U;
inline constexpr uint32_t kMsgHighresImu = 105U;
inline constexpr uint32_t kMsgOpticalFlowRad = 106U;
inline constexpr uint32_t kMsgRangefinder = 173U;
inline constexpr uint32_t kMsgNamedValueFloat = 251U;
inline constexpr uint32_t kMsgStatusText = 253U;

struct MsgMeta {
    uint8_t crc_extra;
    uint8_t full_len;
    bool known;
};

[[nodiscard]] constexpr MsgMeta lookup_meta(uint32_t msgid) noexcept {
    switch (msgid) {
        case kMsgHeartbeat:         return MsgMeta{50U,  9U,  true};
        case kMsgGpsRawInt:         return MsgMeta{24U,  52U, true};
        case kMsgAttitude:          return MsgMeta{39U,  28U, true};
        case kMsgGlobalPositionInt: return MsgMeta{104U, 28U, true};
        case kMsgCommandLong:       return MsgMeta{152U, 33U, true};
        case kMsgCommandAck:        return MsgMeta{143U, 10U, true};
        case kMsgOpticalFlow:       return MsgMeta{175U, 34U, true};
        case kMsgHighresImu:       return MsgMeta{93U,  63U, true};
        case kMsgOpticalFlowRad:    return MsgMeta{138U, 44U, true};
        case kMsgRangefinder:       return MsgMeta{83U,  8U,  true};
        case kMsgNamedValueFloat:   return MsgMeta{170U, 18U, true};
        case kMsgStatusText:        return MsgMeta{83U,  54U, true};
        default:                    return MsgMeta{0U,   0U,  false};
    }
}

// ============================================================================
// CRC-16/MCRF4XX (X.25) & Strict-Aliasing-Safe Little-Endian Serialization
// ============================================================================
constexpr void crc_accumulate(uint8_t byte, uint16_t& crc) noexcept {
    uint8_t tmp = static_cast<uint8_t>(byte ^ static_cast<uint8_t>(crc & 0xFFU));
    tmp = static_cast<uint8_t>(tmp ^ static_cast<uint8_t>(tmp << 4U));
    crc = static_cast<uint16_t>((crc >> 8U) ^
                                (static_cast<uint16_t>(tmp) << 8U) ^
                                (static_cast<uint16_t>(tmp) << 3U) ^
                                (static_cast<uint16_t>(tmp) >> 4U));
}

inline void put_u16_le(uint8_t* dst, uint16_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void put_i16_le(uint8_t* dst, int16_t v) noexcept {
    put_u16_le(dst, static_cast<uint16_t>(v));
}

inline void put_u32_le(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

inline void put_i32_le(uint8_t* dst, int32_t v) noexcept {
    put_u32_le(dst, static_cast<uint32_t>(v));
}

inline void put_u64_le(uint8_t* dst, uint64_t v) noexcept {
    for (std::size_t i = 0U; i < 8U; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (i * 8U)) & 0xFFU);
    }
}

inline void put_f32_le(uint8_t* dst, float v) noexcept {
    put_u32_le(dst, std::bit_cast<uint32_t>(v));
}

[[nodiscard]] inline uint16_t get_u16_le(const uint8_t* src) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                                 (static_cast<uint16_t>(src[1]) << 8U));
}

[[nodiscard]] inline int16_t get_i16_le(const uint8_t* src) noexcept {
    return static_cast<int16_t>(get_u16_le(src));
}

[[nodiscard]] inline uint32_t get_u32_le(const uint8_t* src) noexcept {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8U) |
           (static_cast<uint32_t>(src[2]) << 16U) |
           (static_cast<uint32_t>(src[3]) << 24U);
}

[[nodiscard]] inline int32_t get_i32_le(const uint8_t* src) noexcept {
    return static_cast<int32_t>(get_u32_le(src));
}

[[nodiscard]] inline uint64_t get_u64_le(const uint8_t* src) noexcept {
    uint64_t out = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        out |= (static_cast<uint64_t>(src[i]) << (i * 8U));
    }
    return out;
}

[[nodiscard]] inline float get_f32_le(const uint8_t* src) noexcept {
    return std::bit_cast<float>(get_u32_le(src));
}

// ============================================================================
// Wire Frame & Encoder (MAVLink v2 framing + zero-truncation + TX telemetry)
// ============================================================================
struct Frame {
    uint32_t msgid;
    uint8_t sysid;
    uint8_t compid;
    uint8_t seq;
    uint8_t len;  // trimmed wire length (tail zero-padded in payload[] on RX)
    std::array<uint8_t, kMaxPayloadBytes> payload;
};

static_assert(std::is_trivially_copyable_v<Frame>);

[[nodiscard]] inline uint8_t trim_trailing_zeros(const uint8_t* payload, uint8_t len) noexcept {
    while (len > 1U && payload[len - 1U] == 0U) {
        --len;
    }
    return len;
}

[[nodiscard]] inline std::size_t encode_frame(uint8_t* out_buf,
                                              std::size_t out_cap,
                                              uint32_t msgid,
                                              uint8_t seq,
                                              uint8_t sysid,
                                              uint8_t compid,
                                              const uint8_t* payload,
                                              uint8_t payload_len,
                                              TxLinkStats* tx_stats = nullptr) noexcept {
    const MsgMeta meta = lookup_meta(msgid);
    if (!meta.known) {
        if (tx_stats != nullptr) {
            ++tx_stats->encode_failures;
        }
        return 0U;
    }

    const uint8_t wire_len = trim_trailing_zeros(payload, payload_len);
    const std::size_t total_bytes = kHeaderBytes + static_cast<std::size_t>(wire_len) + kCrcBytes;
    if (out_cap < total_bytes) {
        if (tx_stats != nullptr) {
            ++tx_stats->encode_failures;
        }
        return 0U;
    }

    out_buf[0] = kStxV2;
    out_buf[1] = wire_len;
    out_buf[2] = 0U;  // incompat_flags (unsigned)
    out_buf[3] = 0U;  // compat_flags
    out_buf[4] = seq;
    out_buf[5] = sysid;
    out_buf[6] = compid;
    out_buf[7] = static_cast<uint8_t>(msgid & 0xFFU);
    out_buf[8] = static_cast<uint8_t>((msgid >> 8U) & 0xFFU);
    out_buf[9] = static_cast<uint8_t>((msgid >> 16U) & 0xFFU);

    if (wire_len > 0U) {
        std::memcpy(out_buf + kHeaderBytes, payload, wire_len);
    }

    uint16_t crc = kX25InitCrc;
    for (std::size_t i = 1U; i < kHeaderBytes + static_cast<std::size_t>(wire_len); ++i) {
        crc_accumulate(out_buf[i], crc);
    }
    crc_accumulate(meta.crc_extra, crc);

    out_buf[kHeaderBytes + wire_len] = static_cast<uint8_t>(crc & 0xFFU);
    out_buf[kHeaderBytes + wire_len + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);

    if (tx_stats != nullptr) {
        tx_stats->record_tx(total_bytes, payload_len, wire_len);
    }
    return total_bytes;
}

// ============================================================================
// Streaming MAVLink v2 parser (zero heap; bounded suffix search on CRC failure)
// ============================================================================
class Parser {
public:
    // Consumes one wire byte. Returns true ONLY when a CRC-verified known frame lands in `out`.
    [[nodiscard]] bool parse_byte(uint8_t byte, Frame& out) noexcept {
        ++stats_.rx_bytes;

        switch (state_) {
            case State::WaitStx:
                if (byte == kStxV2) {
                    crc_ = kX25InitCrc;
                    hdr_idx_ = 0U;
                    state_ = State::Header;
                }
                return false;

            case State::Header:
                hdr_[hdr_idx_++] = byte;
                crc_accumulate(byte, crc_);
                if (hdr_idx_ < 9U) {
                    return false;
                }
                return on_header_complete();

            case State::Payload:
                if (active_known_) {
                    cur_frame_.payload[pay_idx_] = byte;
                }
                crc_accumulate(byte, crc_);
                ++pay_idx_;
                if (pay_idx_ >= cur_frame_.len) {
                    state_ = State::CrcLo;
                }
                return false;

            case State::CrcLo:
                rx_crc_ = byte;
                state_ = State::CrcHi;
                return false;

            case State::CrcHi:
                rx_crc_ = static_cast<uint16_t>(rx_crc_ | (static_cast<uint16_t>(byte) << 8U));
                if (has_signature_) {
                    sig_remaining_ = kSignatureBytes;
                    state_ = State::Signature;
                    return false;
                }
                return finalize_frame(out);

            case State::Signature:
                if (--sig_remaining_ > 0U) {
                    return false;
                }
                return finalize_frame(out);
        }
        reset_fsm();
        return false;
    }

    [[nodiscard]] const RxLinkStats& stats() const noexcept { return stats_; }

    void reset() noexcept {
        reset_fsm();
        stats_ = RxLinkStats{};
        has_seq_ = false;
        last_seq_ = 0U;
        last_sysid_ = 0U;
        last_compid_ = 0U;
    }

private:
    enum class State : uint8_t {
        WaitStx,
        Header,
        Payload,
        CrcLo,
        CrcHi,
        Signature,
    };

    void reset_fsm() noexcept {
        state_ = State::WaitStx;
        hdr_idx_ = 0U;
        pay_idx_ = 0U;
        sig_remaining_ = 0U;
        active_known_ = false;
        has_signature_ = false;
        tentative_ = false;
    }

    // A speculative short prefix can straddle the *real* next marker. Do
    // not let a bogus unknown length consume the following good packet.
    void reject_header() noexcept {
        reset_fsm();
        for (std::size_t i = 0; i < hdr_.size(); ++i) {
            if (hdr_[i] != kStxV2) continue;
            crc_ = kX25InitCrc;
            for (std::size_t j = i + 1; j < hdr_.size(); ++j) {
                hdr_[hdr_idx_++] = hdr_[j];
                crc_accumulate(hdr_[j], crc_);
            }
            state_ = State::Header;
            tentative_ = true;
            break;
        }
    }

    [[nodiscard]] bool on_header_complete() noexcept {
        const uint8_t len = hdr_[0];
        const uint8_t incompat = hdr_[1];
        const uint8_t seq = hdr_[3];
        const uint8_t sysid = hdr_[4];
        const uint8_t compid = hdr_[5];
        const uint32_t msgid = static_cast<uint32_t>(hdr_[6]) |
                               (static_cast<uint32_t>(hdr_[7]) << 8U) |
                               (static_cast<uint32_t>(hdr_[8]) << 16U);

        if ((incompat & static_cast<uint8_t>(~kIncompatFlagSigned)) != 0U) {
            ++stats_.incompat_drops;
            reject_header();
            return false;
        }

        const MsgMeta meta = lookup_meta(msgid);
        if (tentative_ && !meta.known) {
            reject_header();
            return false;
        }
        if (meta.known && len > meta.full_len) {
            ++stats_.crc_errors;
            reject_header();
            return false;
        }

        has_signature_ = (incompat & kIncompatFlagSigned) != 0U;
        active_known_ = meta.known;
        active_crc_extra_ = meta.crc_extra;

        cur_frame_.msgid = msgid;
        cur_frame_.sysid = sysid;
        cur_frame_.compid = compid;
        cur_frame_.seq = seq;
        cur_frame_.len = len;
        if (active_known_) {
            // Restore MAVLink v2 zero-truncated tail bytes before schema unpack
            const std::size_t pad_len = static_cast<std::size_t>(meta.full_len) - len;
            if (pad_len > 0U) {
                std::memset(cur_frame_.payload.data() + len, 0, pad_len);
            }
        }

        pay_idx_ = 0U;
        state_ = (len > 0U) ? State::Payload : State::CrcLo;
        return false;
    }

    // Only after rejecting a known unsigned frame: the next STX may already
    // be in the consumed payload or CRC. Retain ONE incomplete known prefix.
    // No recursion, nested packet delivery, replay queue or RX double-counting.
    void recover_suffix() noexcept {
        auto* bytes = cur_frame_.payload.data();
        const std::size_t n = cur_frame_.len;
        if (n + kCrcBytes > cur_frame_.payload.size()) return;
        put_u16_le(bytes + n, rx_crc_);
        for (std::size_t i = 0; i < n + kCrcBytes; ++i) {
            if (bytes[i] != kStxV2) continue;
            const auto* start = bytes + i;
            const auto size = n + kCrcBytes - i;
            if (size >= 3U && start[2] != 0U) continue;
            if (size >= kHeaderBytes) {
                const auto id = static_cast<uint32_t>(start[7]) |
                                (static_cast<uint32_t>(start[8]) << 8U) |
                                (static_cast<uint32_t>(start[9]) << 16U);
                const auto meta = lookup_meta(id);
                if (!meta.known || start[1] > meta.full_len ||
                    size >= kHeaderBytes + start[1] + kCrcBytes) continue;
            }
            crc_ = kX25InitCrc;
            for (std::size_t j = 1; j < size && j < kHeaderBytes; ++j) {
                hdr_[hdr_idx_++] = start[j];
                crc_accumulate(start[j], crc_);
            }
            state_ = State::Header;
            tentative_ = true;
            if (size < kHeaderBytes) return;
            const auto tail = size - kHeaderBytes;
            const auto body = tail > start[1] ? start[1] : tail;
            if (tail > body) rx_crc_ = start[kHeaderBytes + body];
            // Move before on_header_complete zero-pads the new payload.
            std::memmove(bytes, start + kHeaderBytes, body);
            (void)on_header_complete();
            for (std::size_t j = 0; j < body; ++j) crc_accumulate(bytes[j], crc_);
            pay_idx_ = static_cast<uint8_t>(body);
            if (body == cur_frame_.len) state_ = tail > body ? State::CrcHi : State::CrcLo;
            return;
        }
    }

    [[nodiscard]] bool finalize_frame(Frame& out) noexcept {
        const bool was_known = active_known_;
        const bool was_signed = has_signature_;
        const bool recovered = tentative_;
        reset_fsm();

        if (!was_known) {
            ++stats_.unknown_msgids;
            return false;
        }

        crc_accumulate(active_crc_extra_, crc_);
        if (rx_crc_ != crc_) {
            ++stats_.crc_errors;
            if (!was_signed) recover_suffix();
            return false;
        }

        if (has_seq_ && cur_frame_.sysid == last_sysid_ && cur_frame_.compid == last_compid_) {
            const uint8_t gap = static_cast<uint8_t>(cur_frame_.seq - last_seq_ - 1U);
            stats_.seq_drops += gap;
        }
        has_seq_ = true;
        last_seq_ = cur_frame_.seq;
        last_sysid_ = cur_frame_.sysid;
        last_compid_ = cur_frame_.compid;

        if (recovered) ++stats_.resync_frames;  // Only CRC-valid completions.
        ++stats_.rx_frames;
        out = cur_frame_;
        return true;
    }

    State state_{State::WaitStx};
    std::array<uint8_t, 9> hdr_{};
    uint8_t hdr_idx_{0U};
    uint8_t pay_idx_{0U};
    uint8_t sig_remaining_{0U};
    uint16_t crc_{kX25InitCrc};
    uint16_t rx_crc_{0U};
    uint8_t active_crc_extra_{0U};
    bool active_known_{false};
    bool tentative_{false};
    bool has_signature_{false};

    Frame cur_frame_{};
    RxLinkStats stats_{};

    bool has_seq_{false};
    uint8_t last_seq_{0U};
    uint8_t last_sysid_{0U};
    uint8_t last_compid_{0U};
};

}  // namespace navpod::mav
