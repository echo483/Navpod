# NavPod

Bare-metal C++23 GPS-denied navigation and electronic-warfare (EW) spoof-detection coprocessor running on an **STM32H753ZIT6 (NUCLEO-H753ZI, Cortex-M7)** with an **Adafruit ISM330DHCX** 6-axis IMU, communicating over **MAVLink v2** with **ArduPilot EKF3**.

**Design constraints:** zero heap (`malloc`/`free`/`new`/`delete` verified absent in the linked ELF), `-fno-exceptions -fno-rtti -fno-threadsafe-statics`, `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion -Wshadow`, lock-free ISR-to-main SPSC ring buffers, and cycle-accurate `DWT->CYCCNT` instrumentation on every pipeline stage.

---

## System Architecture

```text
  +---------------------------+        SPI1 (2 MHz, Mode 3, PA5/PA6/PB5/PD14)
  |  Adafruit ISM330DHCX IMU  |-------------------------------------------------+
  |  416 Hz ODR, ±8g, ±1000dps|                                                 |
  +---------------------------+                                                 v
                                                          +---------------------------------------+
                                                          |     STM32H753ZIT6 (Cortex-M7, 64MHz)  |
                                                          |  16 KB L1 I-Cache | 128 KB 0-WS DTCM  |
  +---------------------------+                           |                                       |
  |  ArduPilot SITL / FC      |   USART3 (115200 8N1)     |  TIM2 200 Hz ISR (NVIC prio 2)        |
  |  EKF3:                    |   16B HW FIFO, prio 1     |    -> SPI1 13B burst + DWT timestamp  |
  |   SRC1 = GPS              |<=========================>|    -> SpscRingBuffer<ImuPacket, 64>   |
  |   SRC2 = OpticalFlow / DR |   RX: GPS_RAW_INT,        |    -> DeadReckoning (main)            |
  |                           |       OPTICAL_FLOW,       |                                       |
  |  Accepts MAV_CMD 42007    |       ATTITUDE, CMD_ACK   |  USART3 Full-Duplex ISR (NVIC prio 1) |
  |  (SET_EKF_SOURCE_SET)     |   TX: ATTITUDE (20 Hz),   |    -> 512B RX / 1024B TX SPSC rings   |
  +---------------------------+       CMD_LONG (42007),   |    -> MavlinkParser (zero-heap)       |
                                      DWT metrics (2 Hz)  |    -> Body->NED yaw rotation          |
                                                          |    -> SpoofDetector (chi-sq NIS FSM)  |
                                                          |    -> ACK-latched EKF3 failover + LD3 |
                                                          +---------------------------------------+
```

---

## Measured Silicon Performance (NUCLEO-H753ZI @ 64 MHz HSI, 200 Hz)

All on-target timings are measured directly with the Cortex-M7 cycle counter (`DWT->CYCCNT`) and streamed over MAVLink `NAMED_VALUE_FLOAT`. Moving from polling TX + uncached Flash → L1 I-Cache + async UART TX → **SPI1 DMA (`DMA1`/`DMAMUX1`, `RAM_D2` @ `0x30000000`) + MPU Non-Cacheable Region 0 + L1 D-Cache** cut ISR CPU blocking by **8.75x** and total loop WCET to **1.26% CPU** ([`docs/bringup/08_spi1_dma_live.txt`](docs/bringup/08_spi1_dma_live.txt)):

| Metric | Baseline (Polling TX, No Cache) | I-Cache + Async TX (Polled SPI) | **SPI1 DMA + MPU + I+D-Cache** | Total Gain |
|---|---:|---:|---:|---|
| `isr_avg_us` (CPU time inside IMU ISR) | `60.49 µs` | `57.98 µs` | **`6.63 µs`** (`8.48 µs` max) | **8.75x less ISR blocking** (`-88.6%`) |
| `spi_avg_us` (13B SPI1 wire @ 2 MHz) | `60.49 µs` | `57.98 µs` | **`57.12 µs`** (background DMA) | Hardware-offloaded |
| `dr_avg_us` (`DeadReckoning::update_imu`) | `61.50 µs` | `30.39 µs` | **`23.11 µs`** | **2.66x faster** (`-62.4%`) |
| `dr_wcet_us` (worst-case DR) | `70.80 µs` | `38.09 µs` | **`31.09 µs`** | **2.28x faster** (`-56.1%`) |
| `enc_max_us` (MAVLink v2 encode) | `24.55 µs` | `13.08 µs` | **`10.80 µs`** | **2.27x faster** (`-56.0%`) |
| `spoof_us` (on-chip chi-sq NIS + FSM) | — | `5.38 µs` | **`5.38 µs`** | Deterministic |
| `e2e_max_us` (full main-loop WCET) | — | `78.83 µs` | **`62.97 µs`** | **1.26% CPU** of 5,000 µs budget |
| `ring_hwm` (IMU SPSC ring backlog) | `4 / 64` | `0 / 64` | **`0 / 64`** | Zero backlog |
| Errors (`ring / rx / tx / spi / dma`) | `0 / — / — / — / —` | `0 / 0 / 0 / 0 / —` | **`0 / 0 / 0 / 0 / 0`** | >57k DMA bursts, 0 drops |
| Flash / DTCM / RAM_D2 / Heap | `17.9 KB / — / — / 0` | `21.8 KB / 4.9 KB / 0 / 0` | **`22.5 KB / 5.5 KB / 64 B / 0`** | Zero heap verified via `nm` |

**Stationary IMU calibration (`docs/bringup/04_imu_cal_and_tilt.txt`):** 2 s boot gyro bias calibration reduced yaw drift from `1.67 °/s` to **`-0.003 °/s`** (550x reduction); dynamic desk tilt verified smooth roll (`-30.0°..+44.4°`) and pitch (`-46.7°..+20.7°`).

---

## Live ArduPilot SITL Hardware-in-the-Loop Failover

Verified end-to-end between real `arducopter` SITL (`EK3_SRC1=GPS`, `EK3_SRC2=OpticalFlow`) and real STM32H753 + ISM330DHCX hardware over `/dev/ttyACM0` (`tools/sitl_hil_bridge.py`, transcript in [`docs/bringup/07_hil_sitl_spoof_failover.txt`](docs/bringup/07_hil_sitl_spoof_failover.txt)):

1. **Nominal (`0.0–8.0 s`):** `ew_state=0`, `ew_nis=0.00`, `240` RX frames parsed (`0` overruns).
2. **GPS Spoof (`8.0–18.0 s`, `+6.0 m/s` injected into raw `GPS_RAW_INT`):**
   - STM32 rotates body-frame `OPTICAL_FLOW` into NED via autopilot `ATTITUDE` yaw and computes `ew_nis = 293.88` (theoretical: `6.0² / 0.35² = 293.88`).
   - Trips `GpsDenied` in **`495.0 ms`** (exact 5 ticks @ 10 Hz), lights **LD3 Red**, and sends `MAV_CMD_SET_EKF_SOURCE_SET(42007, param1=2)`.
   - ArduPilot SITL returns `COMMAND_ACK(42007, result=0 ACCEPTED)` at **`515.7 ms`** (`20.7 ms` round-trip) and logs `EKF3 IMU0/IMU1 fusing optical flow`. STM32 halts retries upon receiving `ACK`.
3. **Recovery (`18.0–28.0 s`):** `ew_nis` drops to `0.00`; hysteresis holds `GpsDenied` for exact 50 clean ticks (`5.05 s`), then turns **LD3 Red OFF** and commands `EKF3 -> SRC1` (`ACK result=0` in `20 ms`).

---

## Bring-Up & Hardware Debug Evidence

Every hardware milestone is logged under [`docs/bringup/`](docs/bringup/):

| Artifact | What It Proves |
|---|---|
| [`01_swd_spi1_hang.txt`](docs/bringup/01_swd_spi1_hang.txt), [`02_gdb_spi1_state.txt`](docs/bringup/02_gdb_spi1_state.txt) | OpenOCD + GDB root-cause of initial SPI1 hang: clock path was healthy (`D2CCIP1R=0x4000`), silicon latched `SPI1->SR.MODF` (`0x0202`) and cleared `CFG2.MASTER` because `CR1.SSI` was set after `CFG2`. Fixed with `SSI`-first init, `IFCR` clear, and wrap-safe `DWT->CYCCNT` 1 ms deadline. |
| [`03_imu_live_bringup.txt`](docs/bringup/03_imu_live_bringup.txt), [`04_imu_cal_and_tilt.txt`](docs/bringup/04_imu_cal_and_tilt.txt) | Live ISM330DHCX `WHO_AM_I=0x6B`, 2 s gyro bias calibration (`-0.003 °/s` yaw drift), 3-axis dynamic tilt response, 0 live bad frames. |
| [`05_spi1_200hz_24mhz.sr`](docs/bringup/05_spi1_200hz_24mhz.sr), [`06_spi1_200hz_ospeed_low_decoded.txt`](docs/bringup/06_spi1_200hz_ospeed_low_decoded.txt) | 24 MHz Saleae/FX2LAFW SPI Mode 3 capture: verified `2.008 MHz` SCK, `200.78 Hz` TIM2 (`4.981 ms`), `57.54 µs` `CS`-low (`104` SCK edges), raw MISO bytes decoding directly to `1.0040 g` gravity and `-0.57° / +1.06°` tilt (within `0.03°` of MAVLink). Lowered SPI1 `OSPEEDR` to Low (`0`) and isolated a 1-sample (`41.7 ns`) `CS` glitch as an unshielded FX2 probe artifact rather than a DUT fault. |
| [`07_hil_sitl_spoof_failover.txt`](docs/bringup/07_hil_sitl_spoof_failover.txt) | Full closed-loop ArduPilot SITL ↔ STM32H753 spoof detection, EKF3 switchover (`SRC1 -> SRC2 -> SRC1`), ACK handshake, and optimized `DWT->CYCCNT` metrics. |

---

## Host Unit Tests & Microbenchmarks

Host `core/` and `drivers/` compile with **ASan + UBSan** (`-O2`, 6/6 tests passing):
- `ring_buffer`, `spoof_detector` (including `NaN` rejection and `flow_timeout_us` staleness), `dead_reckoning`, `mavlink_v2` (CRC-16/MCRF4XX verified against `pymavlink`), `metrics`, `ism330dhcx` (mock `SpiBus`).

Host microbenchmarks (`bench/bench_core.cpp`, `-O3 -fno-math-errno`, x86_64; auto-links Google Benchmark when `libbenchmark-dev` is installed):
- `SpscRingBuffer push+pop`: **`7.09 ns/op`**
- `SpoofDetector::update`: **`4.38 ns/op`**
- `DeadReckoning::update_imu`: **`37.59 ns/op`**
- `MAVLink v2 encode_attitude`: **`85.46 ns/op`**

---

## Bench Wiring (NUCLEO-H753ZI UM2407 Fig. 18 ↔ Adafruit ISM330DHCX)

| ISM330DHCX (Bottom Host Row) | NUCLEO-H753ZI Zio Header (Outer Arduino Columns) | STM32H753 Pin |
|---|---|---|
| `VIN` | `CN8` outer-left, pin 7 (`+3V3`) | 3.3 V |
| `GND` | `CN7` outer-right, pin 8 (`GND`) | GND |
| `SCL` (SCK) | `CN7` outer-right, pin 10 (`D13`) | `PA5` (SPI1 AF5) |
| `DO` (MISO) | `CN7` outer-right, pin 12 (`D12`) | `PA6` (SPI1 AF5) |
| `SDA` (MOSI) | `CN7` outer-right, pin 14 (`D11`) | `PB5` (SPI1 AF5) |
| `CS` | `CN7` outer-right, pin 16 (`D10`) | `PD14` (GPIO CS#) |

---

## Build, Flash & Run

```bash
# 1. Host tests (ASan + UBSan) and microbenchmarks
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
./build/bench_core

# 2. Bare-metal STM32H753 firmware + zero-heap verification
make -C firmware/stm32h753 clean all size
arm-none-eabi-nm firmware/stm32h753/build/navpod_h753.elf | grep -E " (malloc|free|calloc|realloc|_Znw|_Zda|_Zdl)\b" || echo "ZERO HEAP"

# 3. Flash NUCLEO-H753ZI over STLINK-V3 (connects under hardware reset)
make -C firmware/stm32h753 flash

# 4. Monitor live telemetry (MAVLink v2 @ 115200)
python3 -u tools/mav_monitor.py --port /dev/ttyACM0 --baud 115200 --duration 15
```

---

## Next on Bench

- **MTF-01P optical flow + ToF rangefinder** over UART (`USART2`/`UART4`) to close physical GPS-denied 3D velocity and altitude hold on hardware.
- **Magnetometer + barometer** integration for heading-locked yaw and barometric altitude.
- **Hardening for flight:** SPI1 DMA, `INT1` EXTI data-ready sync, 480 MHz PLL clock tree, and Independent Watchdog (`IWDG`).
