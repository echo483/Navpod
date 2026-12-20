#pragma once

#include <concepts>
#include <cstddef>
#include <cstdint>

namespace navpod::hal {

enum class BusStatus : uint8_t {
    Ok = 0U,
    Timeout = 1U,
    Nack = 2U,
    BadDeviceId = 3U,
    InvalidArg = 4U,
    ConfigMismatch = 5U,
    DeviceError = 6U,
};

// Zero-vtable C++23 bus concepts.
// Concrete board implementations (STM32H753 SPI1/I2C1, host mocks) satisfy these
// at compile time so drivers stay 100% portable and inline cleanly under -O2.
template <typename T>
concept SpiDevice = requires(T& dev, const uint8_t* tx, uint8_t* rx, std::size_t len) {
    // Full-duplex transaction: asserts CS low, clocks `len` bytes, deasserts CS high.
    // Either `tx` (sends 0x00) or `rx` (discards MISO) may be nullptr.
    { dev.transfer(tx, rx, len) } noexcept -> std::same_as<BusStatus>;
};

template <typename T>
concept I2cDevice = requires(T& dev,
                             uint8_t addr7,
                             const uint8_t* tx,
                             std::size_t tx_len,
                             uint8_t* rx,
                             std::size_t rx_len) {
    { dev.write_read(addr7, tx, tx_len, rx, rx_len) } noexcept -> std::same_as<BusStatus>;
};

}  // namespace navpod::hal
