# NavPod | Embedded sensor processing and hardware-in-the-loop testing

NavPod reads a physical six-axis IMU at 200 Hz on an STM32H753 and exchanges MAVLink telemetry with ArduPilot running in simulation. The bench question: **Can a bare-metal C++ loop service incoming serial traffic and still finish each IMU update within 5 ms?**

Across two 90-second attitude-telemetry tests, the board’s receive counter matched all 3,597 frames sent. In those runs the maximum observed time from timer release to estimator completion remained **93 µs**, with no reported late completions or queue overruns. [Test method and results](docs/bringup/11_hil_telemetry.md) · [Logic analyzer capture](docs/bringup/12_spi1_dma_24mhz.sr) · [Firmware](firmware/stm32h753/main.cpp)

**Scope:** The STM32, IMU and serial link are physical. The autopilot and navigation inputs for the separate failover experiment are simulated. These tests measure bench performance, not flight accuracy or physical GPS-denied navigation.

**Design:** C++23 without dynamic allocation, single-producer/single-consumer queues between interrupts and the foreground loop, and non-cacheable DMA buffers in D2 SRAM. A bounded UART receive budget lets the foreground loop revisit the IMU queue even when traffic continues.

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

## Bench measurements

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

## Simulated source-selection test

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

Host `core/` and `drivers/` compile with **ASan + UBSan** (`-O2`, 6/6 tests passing):
- `ring_buffer`, `spoof_detector` (including `NaN` rejection and `flow_timeout_us` staleness), `dead_reckoning`, `mavlink_v2` (CRC-16/MCRF4XX verified against `pymavlink`), `metrics`, `ism330dhcx` (mock `SpiBus`).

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

## Build, Flash & Run

```bash
# 1. Host tests (ASan + UBSan) and microbenchmarks
cmake -S . -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure
./build/bench_core

# 2. Bare-metal STM32H753 firmware + zero-heap verification
make -C firmware/stm32h753 clean all size
# Inspect the demangled symbol table. A successful check prints no allocator matches.
arm-none-eabi-nm -C firmware/stm32h753/build/navpod_h753.elf > build/navpod-symbols.txt &&
  awk '/ (malloc|free|calloc|realloc|_malloc_r|_free_r|operator new|operator delete)([( ]|$)/ {print; found=1} END {exit found}' build/navpod-symbols.txt

# 3. Flash NUCLEO-H753ZI over STLINK-V3 (connects under hardware reset)
make -C firmware/stm32h753 flash

# 4. Monitor live telemetry (MAVLink v2 @ 115200); live tools need: pip install pyserial pymavlink
python3 -u tools/mav_monitor.py --port /dev/ttyACM0 --baud 115200 --duration 15
```

---

## Known limitations

- The core runs from the 64 MHz HSI oscillator. The PLL and an external reference are not configured. SPI and TIM2 both measured about 0.41% fast against the analyzer clock; neither clock is calibrated.
- TIM2 starts each IMU read. The sensor runs at its own 416 Hz output rate and its data-ready pin is unused, so sample age within each read is not measured.
- No independent watchdog yet.
- One physical sensor. Autopilot, GPS and optical-flow inputs are simulated.
- Timing maxima are observed values from bench runs, not a worst-case analysis.

## Next on the bench

Characterize the physical optical-flow/range module, barometer and magnetometer separately before integrating them. Revisit scheduling only if the additional workloads justify it.
