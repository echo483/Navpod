# NavPod | Embedded sensor processing and hardware-in-the-loop testing

NavPod runs a 200 Hz inertial estimator on an STM32H753. SPI DMA supplies the IMU; a foreground loop reads a BMP388 barometer and LIS3MDL magnetometer over I²C. The engineering question is whether those slower sensors and MAVLink traffic can coexist with the **5 ms IMU deadline**.

**V3.2 stationary bench:** 53,257 complete MAVLink frames in five minutes, no sequence gaps in the measured window and 98 µs maximum observed release-to-estimator latency. All three sensors stayed fresh in the measured windows after three cold and three warm starts. Two limitations matter: the MCU reported cold-start RX framing errors and gyro-only yaw drifted about 70°/min after cold startup. [Measurements, methods and open issues](docs/bringup/sensor-review.md).

**Earlier IMU-only firmware:** Across two 90-second attitude-telemetry tests, the board’s receive counter matched all 3,597 frames sent. In those runs the maximum observed time from timer release to estimator completion remained **93 µs**, with no reported late completions or queue overruns. [Test method and results](docs/bringup/11_hil_telemetry.md) · [Logic analyzer capture](docs/bringup/12_spi1_dma_24mhz.sr) · [Firmware](firmware/stm32h753/main.cpp)

**Scope:** The board, three sensors and serial link are physical. The autopilot and navigation inputs for the separate failover experiment are simulated. These tests measure bench performance, not flight accuracy or physical GPS-denied navigation.

**Design:** C++23 without dynamic allocation, single-producer/single-consumer queues between interrupts and the foreground loop, and non-cacheable DMA buffers in D2 SRAM. A bounded UART receive budget lets the foreground loop revisit the IMU queue even when traffic continues.

## System architecture — IMU and simulated autopilot path

```text
  +---------------------------+        SPI1 (2 MHz, Mode 3, PA5/PA6/PB5/PD14)
  |  Adafruit ISM330DHCX IMU  |-------------------------------------------------+
  |  416 Hz ODR, ±8g, ±1000dps|                                                 |
  +---------------------------+                                                 v
                                                          +---------------------------------------+
                                                          |     STM32H753ZIT6 (Cortex-M7, 64MHz)  |
                                                          |  16 KB L1 I-Cache | 128 KB 0-WS DTCM  |
  +---------------------------+                           |                                       |
  |  ArduPilot SITL / FC      |   USART3 (115200 8N1)     |  TIM2 200 Hz ISR (prio 2): start DMA  |
  |  EKF3:                    |   16B HW FIFO, prio 1     |  DMA1 RX-complete ISR (prio 2):       |
  |   SRC1 = GPS              |<=========================>|    -> check DMA + SPI status, decode  |
  |   SRC2 = OpticalFlow / DR |   RX: GPS_RAW_INT,        |    -> SPSC queue -> DeadReckoning     |
  |                           |       OPTICAL_FLOW,       |                                       |
  |  Accepts MAV_CMD 42007    |       ATTITUDE, CMD_ACK   |  USART3 Full-Duplex ISR (NVIC prio 1) |
  |  (SET_EKF_SOURCE_SET)     |   TX: ATTITUDE (20 Hz),   |    -> 512B RX / 1024B TX SPSC rings   |
  +---------------------------+       CMD_LONG (42007),   |    -> MavlinkParser (zero-heap)       |
                                      Timing data (2 Hz)  |    -> Body->NED yaw rotation          |
                                                          |    -> SpoofDetector (chi-sq NIS FSM)  |
                                                          |    -> ACK-latched EKF3 failover + LD3 |
                                                          +---------------------------------------+
```

---

## Earlier IMU-only bench measurements

| Measurement | Result | Interpretation |
|---|---:|---|
| Timer release to estimator completion | 93 µs max observed | TIM2 elapsed time, including the transfer and queue wait. Not CPU utilization. |
| Timed ISR sections, mean | 6.63 → 3.57 µs | [Earlier DMA build](docs/bringup/08_spi1_dma_live.txt) vs. [reset capture](docs/bringup/10_tim2_reset_live.txt). Excludes queue publication and exception overhead. |
| IMU queue peak | 1 packet | Measured after publication. No backlog growth observed under [10 and 50 Hz input](docs/bringup/11_hil_telemetry.md). |
| Physical SPI transaction | 56.76 µs mean CS-low time | [24 MS/s trace](docs/bringup/12_spi1_dma_24mhz.sr): 201 bursts, 104 clocks per burst, command `0xA2`. |

DWT cycle counts measure selected code regions. TIM2 measures elapsed time across sleep. The logic analyzer measures transitions at the pins. The three clocks and measurement boundaries are not interchangeable. Firmware maxima accumulate from startup; they are not guaranteed worst-case execution times. [Timing review](docs/bringup/09_tim2_review.md)

### Reproduce the telemetry analysis without hardware

From the repository root with Python 3.10+:

```bash
python3 tools/hil_summary.py docs/bringup/11_hil_telemetry.jsonl.gz
```

The capture contains timestamped events from the first run. Compare transmitted frames against the board counter delta, then inspect reporting gaps, peripheral errors and late completions. The [report](docs/bringup/11_hil_telemetry.md) also describes the reversed-order repeat.

## Closed-loop regression

[Bench results and replay](docs/bringup/14_closed_loop.md) — real MCU, simulated vehicle. Source selection, navigation and serial integrity have separate checks. A source switch is not a successful recovery.

### Historical command-only test

[Current run, firmware `2c07ed1`](docs/bringup/13_hil_failover_2c07ed1.txt) · [Historical run, `1e3485b`](docs/bringup/07_hil_sitl_spoof_failover.txt)

**Result: both commands acknowledged; active estimator source not independently verified.** This 28-second simulation is separate from the two telemetry load tests above. The bridge observed a request for source 2 at 8.54 s and a return request for source 1 at 23.06 s. SITL accepted both. The final board report returned to state 0. The nine “EKF status transitions” in the raw summary count matching status messages about startup, alignment and origin, not nine source changes.

The host measured 536.5 ms from the simulated input phase change to observing the first request and 557.0 ms to its ACK. These include input scheduling, serial transport and host polling. Neither measures CPU execution time or confirms when the estimator changed sources.

| Current run | Observation |
|---|---|
| Release to estimator completion | 96 µs observed maximum; zero reported late completions, peak IMU queue depth one |
| Timed ISR regions | 3.583 µs mean, 5.593 µs observed maximum |
| IMU update | 23.466 µs mean, 30.609 µs maximum. The reported p99 is a histogram upper bound capped at the maximum. |
| Diagnostics | Two cumulative USART error events; no initial counter snapshot to attribute them to this test. No reported queue overruns, SPI or DMA faults. |

**Timing caveat:** `spi_avg_us` ended at 4.365 µs. It is a DWT cycle bracket that can exclude sleep, not elapsed wire time. A 13-byte burst at nominal 2 MHz requires 52 µs of clocking alone. The cause of the discrepancy is unresolved; use the [external capture](docs/bringup/12_spi1_dma_capture.md) for physical timing. The capture was not simultaneous with this run.

## Bring-Up & Hardware Debug Evidence

Every hardware milestone is logged under [`docs/bringup/`](docs/bringup/):

| Artifact | What It Proves |
|---|---|
| [`01_swd_spi1_hang.txt`](docs/bringup/01_swd_spi1_hang.txt), [`02_gdb_spi1_state.txt`](docs/bringup/02_gdb_spi1_state.txt) | OpenOCD + GDB root-cause of initial SPI1 hang: clock path was healthy (`D2CCIP1R=0x4000`), silicon latched `SPI1->SR.MODF` (`0x0202`) and cleared `CFG2.MASTER` because `CR1.SSI` was set after `CFG2`. Fixed with `SSI`-first init, `IFCR` clear, and wrap-safe `DWT->CYCCNT` 1 ms deadline. |
| [`03_imu_live_bringup.txt`](docs/bringup/03_imu_live_bringup.txt), [`04_imu_cal_and_tilt.txt`](docs/bringup/04_imu_cal_and_tilt.txt) | Live ISM330DHCX `WHO_AM_I=0x6B`, 2 s gyro bias calibration (`-0.003 °/s` yaw drift), 3-axis dynamic tilt response, 0 live bad frames. |
| [`05_spi1_200hz_24mhz.sr`](docs/bringup/05_spi1_200hz_24mhz.sr), [`06_spi1_200hz_ospeed_low_decoded.txt`](docs/bringup/06_spi1_200hz_ospeed_low_decoded.txt) | 24 MHz Saleae/FX2LAFW SPI Mode 3 capture: verified `2.008 MHz` SCK, `200.78 Hz` TIM2 (`4.981 ms`), `57.54 µs` `CS`-low (`104` SCK edges), raw MISO bytes decoding directly to `1.0040 g` gravity and `-0.57° / +1.06°` tilt (within `0.03°` of MAVLink). Lowered SPI1 `OSPEEDR` to Low (`0`) and isolated a 1-sample (`41.7 ns`) `CS` glitch as an unshielded FX2 probe artifact rather than a DUT fault. |
| [`07_hil_sitl_spoof_failover.txt`](docs/bringup/07_hil_sitl_spoof_failover.txt) | Historical simulated source-selection experiment on `1e3485b`; see [13](docs/bringup/13_hil_failover_2c07ed1.txt) for the current command and ACK log. |
| [`08`](docs/bringup/08_spi1_dma_live.txt), [`09`](docs/bringup/09_tim2_review.md), [`10`](docs/bringup/10_tim2_reset_live.txt) | SPI DMA baseline, then the hardened `2c07ed1` build: moving and stationary captures, reset repeat. |
| [`11_hil_telemetry.md`](docs/bringup/11_hil_telemetry.md) | Two 90 s load tests with live SITL attitude at 10 and 50 Hz, opposite orders. Raw events archived. |
| [`12_spi1_dma_capture.md`](docs/bringup/12_spi1_dma_capture.md) | Logic analyzer capture of the `2c07ed1` build: channel map, decode command and measured bus timing. |

---

## Host Unit Tests & Microbenchmarks

Host `core/` and `drivers/` compile with **ASan + UBSan** on the host:
- `ring_buffer`, `spoof_detector` (including `NaN` rejection and `flow_timeout_us` staleness), `dead_reckoning`, `mavlink_v2` (CRC-16/MCRF4XX verified against `pymavlink`), `metrics`, `ism330dhcx` (mock `SpiBus`).

- `sensors` checks both I2C drivers, including synthetic trim compared against Bosch BMP3 SensorAPI v2.0.6, failed transactions and stale slots. `sensor_wire` uses `.venv/bin/python` (pyserial and pymavlink) when present at configure time to check the actual C++ encoder and monitor, including damaged input.

Host microbenchmarks use `bench/bench_core.cpp` with Google Benchmark when available. Compare results on the same host; they do not predict Cortex-M7 timing.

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

## V3.2 — physical sensor bench

**Wiring:** PB8 SCL (CN7-2), PB9 SDA (CN7-4), common ground and 3.3 V. For this LIS3MDL breakout in I²C mode, leave the 3.3 V address jumper open and tie DO/AD1 to GND. Do not use that strap for SPI output. [Why the onboard 10 kΩ pull-down was not enough](docs/bringup/sensor-review.md#doad1-grounded--first-successful-d1-capture).

I2C1 targets 100 kHz; an earlier trace measured approximately 104.9 kHz. `drivers/bmp388.hpp` (0x77) reads 21 trim bytes once and compensates pressure using the temperature from the same burst. `drivers/lis3mdl.hpp` (0x1C) enables continuous conversion, ±4 G and block data update. Both check data-ready before reading. Only fresh results reach UART. Relative baro height now feeds the estimator; magnetic yaw is disabled pending calibration.

```text
TIM2 → SPI1 DMA → IMU ring → foreground DR (200 Hz) → IMU telemetry (20 Hz)
                                ↓ after DR, by IMU release time
5 ms slots repeating:   BMP poll | free | LIS poll | free
                          25 Hz             40 Hz    (sensor ODRs)
```

`core/sensor_schedule.hpp` skips slots starting ≥1.5 ms late. A status read and a six-byte burst have separate 0.9 and 1.4 ms budgets, plus GPIO recovery on timeout. These are not measured worst cases. An init error disables only that device until reboot; a runtime fault drops the reading and retries next slot. A stuck shared bus can affect both devices. `bmp_init` and `mag_init` use `hal::BusStatus` (0 = OK). Watch `bmp_n` / `mag_n` advance, not just `sens_err`: a silent sensor may never report ready. `sens_max` measures the slow slot through enqueue in µs, outside legacy `e2e_max_us`. `tim_dr_us` measures IMU release to DR completion, including waiting behind prior work.

`HIGHRES_IMU` carries independent updates. Read `fields_updated`: 0x003f = FRD acceleration and gyro, 0x01c0 = uncalibrated chip-axis gauss, 0x1200 = hPa and °C. Other fields are NaN. IMU timestamps mark TIM2 release; I2C timestamps mark host MCU read completion, not physical conversion time. See [bench review and acceptance checks](docs/bringup/sensor-review.md) for calibration requirements and the before/after distinction. The 115200 8N1 link has a nominal payload capacity of 11.52 kB/s per direction. Event traffic shares the same TX queue.

`sens_state` reports independent freshness and sticky deadline misses. `bmp_boot` records initial/final power settings and error flags. An ACK alone did not catch a stalled pressure stream in V3.1. The new driver verifies sleep and the final configuration before scheduling starts.

## Build, Flash & Run

```bash
# Python 3.10+; configure before CMake so the optional wire test is registered
python3 -m venv .venv
.venv/bin/python -m pip install pyserial==3.5 pymavlink==2.4.50

# 0. One-command offline verification (Debug ASan/UBSan, Release, recorded HIL replay, ARM build & DMA layout)
bash tools/verify.sh

# 1. Host tests (ASan + UBSan) and microbenchmarks
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
./build/bench_core

# 2. Bare-metal STM32H753 firmware + zero-heap verification
make -C firmware/stm32h753 all
# Inspect the demangled symbol table. A successful check prints no allocator matches.
arm-none-eabi-nm -C firmware/stm32h753/build/navpod_h753.elf > build/navpod-symbols.txt &&
  awk '/ (malloc|free|calloc|realloc|_malloc_r|_free_r|operator new|operator delete)([( ]|$)/ {print; found=1} END {exit found}' build/navpod-symbols.txt

# 3. Flash NUCLEO-H753ZI over STLINK-V3 (connects under hardware reset)
make -C firmware/stm32h753 flash

# 4. Monitor live telemetry (MAVLink v2 @ 115200); live tools need: pip install pyserial pymavlink
.venv/bin/python -u tools/mav_monitor.py --port /dev/ttyACM0 --duration 30 --require-health --capture build/after.raw
```

---

## Known limitations

- The core runs from the 64 MHz HSI oscillator. The PLL and an external reference are not configured. SPI and TIM2 both measured about 0.41% fast against the analyzer clock; neither clock is calibrated.
- TIM2 starts each IMU read. The sensor runs at its own 416 Hz output rate and its data-ready pin is unused, so sample age within each read is not measured.
- IWDG1 is health-gated. The closed-loop recordings check advancing kicks, not watchdog expiry or reboot during failover.
- Cold boots showed MCU RX framing errors. No growth during the measured steady windows; strict validation still fails on those boots. See the [reset comparison](docs/bringup/sensor-review.md#reset-results).
- No absolute height or calibrated magnetic heading. Autopilot, GPS and optical-flow inputs are simulated.
- Timing maxima are observed values from bench runs, not a worst-case analysis.

## Next on the bench

[v3.6 RX profiling on silicon](docs/bringup/17_rx_profile.md): matched A/B hardware replays (99,698 B corrupt flood) peaked at 15/511 B in the SPSC RX ring with 0 budget hits; keeping the 255 B `Frame::payload` and 64 B budget. Next: Kalman state estimation and dynamic-flight HIL (turns, acceleration, non-hover trajectories); cold-start framing remains open.