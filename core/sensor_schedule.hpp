#pragma once

#include <cstdint>

namespace navpod {

// 200 Hz TIM2 release, one slot per device every 20 ms. Drop late slots;
// never run catch-up I2C work on queued IMU packets.
enum class SensorSlot { None, Baro, Mag, Missed };
constexpr SensorSlot sensor_slot(uint64_t release_us, uint64_t now_us) noexcept {
    const bool late = now_us - release_us >= 1500U;
    switch ((release_us / 5000U) % 4U) {
        case 1: return late ? SensorSlot::Missed : SensorSlot::Baro;
        case 3: return late ? SensorSlot::Missed : SensorSlot::Mag;
        default: return SensorSlot::None;
    }
}

}  // namespace navpod
