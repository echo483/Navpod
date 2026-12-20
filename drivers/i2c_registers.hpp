#pragma once

#include "hal/bus.hpp"

namespace navpod::drivers {

// Foreground register traffic only. Preserve the last transport error even
// when the next sensor succeeds. No retries or extra bus transactions.
template <hal::I2cDevice Bus>
class RegisterBusMonitor {
public:
    explicit RegisterBusMonitor(Bus& bus) noexcept : bus_(bus) {}

    [[nodiscard]] hal::BusStatus write_read(uint8_t addr, const uint8_t* tx, std::size_t n,
                                           uint8_t* rx, std::size_t len) noexcept {
        const auto status = bus_.write_read(addr, tx, n, rx, len);
        if (status != hal::BusStatus::Ok) {
            // 24 bits fit exactly in NAMED_VALUE_FLOAT: R:1, address:7,
            // requested subaddress:8 (including auto-increment), BusStatus:8.
            const uint32_t reg = tx && n ? tx[0] : 0U;
            last_error_ = (len ? 1U << 23 : 0U) | (uint32_t{addr} << 16) |
                          (reg << 8) | static_cast<uint32_t>(status);
        }
        return status;
    }

    [[nodiscard]] uint32_t last_error() const noexcept { return last_error_; }

private:
    Bus& bus_;
    uint32_t last_error_{};
};

// An idle sensor is not a failed transaction. Only Fresh permits publication.
enum class Poll { Idle, Fresh, Fault, Invalid };

template <hal::I2cDevice Bus, uint8_t Address>
class Registers {
public:
    explicit Registers(Bus& bus) noexcept : bus_(bus) {}

    template <std::size_t N>
    [[nodiscard]] hal::BusStatus read(uint8_t reg, uint8_t (&bytes)[N]) noexcept {
        return bus_.write_read(Address, &reg, 1U, bytes, N);
    }

    [[nodiscard]] hal::BusStatus write(uint8_t reg, uint8_t value) noexcept {
        const uint8_t bytes[]{reg, value};
        return bus_.write_read(Address, bytes, sizeof(bytes), nullptr, 0U);
    }

private:
    Bus& bus_;
};

constexpr uint16_t le16(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

}  // namespace navpod::drivers
