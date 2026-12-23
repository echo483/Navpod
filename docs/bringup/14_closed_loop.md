# 14 · Does switching sources preserve the hover?

**No, not reliably in this setup. All four strict verdicts failed.** Both simulated EKF3 cores selected SRC1 → SRC2 → SRC1 in every recording. Each had two accepted commands and a flow-fusion onset message. Two simulations ended in LAND. The other two remained in GUIDED, but the ramp moved the simulated vehicle well outside the test envelope.

## What ran

```
ArduCopter SITL: vehicle dynamics → simulated GPS, flow, range → EKF3 → controller
                      │ raw GPS, attitude, flow, range               ↑
                      └→ host adapter → ST-Link VCP → STM32 detector ┘ command 42007
                                         ← ACK relayed to MCU
```

The Nucleo, firmware, UART and onboard acquisition were physical. The stationary board did not fly. Its local IMU, barometer and magnetometer did not drive the simulated aircraft. No physical GPS, optical-flow sensor or rangefinder was evaluated. No reset, reflash, SWD stall or analyzer capture in this suite. Checkout `d175abf66ac6e72947de66972b9535df6487c5e6` is not flashed-image attestation.

One recording per case, same powered MCU, fresh ArduCopter `4.8.0-dev (3bcbc4c1)` per case. Startup accelerated; `SIM_SPEEDUP=1` confirmed before simulated takeoff. GUIDED target 12 m, 2 s idle, 7 s baseline, fault, 12 s recovery, 3 s drain. An earlier 5 m pilot entered LAND and crossed the adapter's range cutoff. It is not pooled here. No failsafe was disabled. The final replay rules were refined during analysis; these are exploratory runs, not independent qualification trials.

| Recording / fault duration | Request 2 / 1 (s) | Peak local XY (m) | Peak local speed (m/s) | Peak SIM XY (m) | Last mode | MCU accepted / valid offered |
|---|---:|---:|---:|---:|---|---:|
| [Step](14_step.jsonl.gz) 6 s | 0.514 / 5.014 | 6.63 | 0.74 | 6.57 | LAND | 752 / 752 |
| [Ramp](14_ramp.jsonl.gz) 10 s | 6.727 / 5.016 | 21.22 | 1.48 | 21.04 | GUIDED | 875 / 875 |
| [Blackout](14_blackout.jsonl.gz) 8 s | 3.425 / 5.032 | 32.43 | 4.94 | 6.61 | LAND | 812 / 812 |
| [Flood](14_flood.jsonl.gz) 9 s | 0.512 / 5.062 | 3.05 | 0.49 | 3.15 | GUIDED | 2,176 / 2,282 |

Request times are host monotonic offsets from fault start and removal, not MCU execution times. Peaks cover baseline through recovery. `LOCAL_POSITION_NED` is the estimator, not truth. SIM is DataFlash simulator position, horizontal displacement from the first matched baseline sample using a local tangent approximation. The two maxima need not coincide. Regression limits (<5 m excursion for each, <2 m/s estimated horizontal speed, remain armed in GUIDED, no failsafe) are project checks, not vendor requirements. A cleared failsafe did not restore GUIDED.

## Why the layers disagree

- **Step:** `SIM_GPS1_GLTCH_X=0.00001` degrees plus `SIM_GPS1_GLTV_X=6` m/s. The latter integrates a position offset and clears it at zero. The step triggered an EKF variance warning and LAND after fusion onset. The flood and blackout use velocity only, so they are not matched controls for the position step.
- **Ramp:** 0.05 m/s increments every 0.2 s. The ideal residual threshold is 1.301 m/s. The first residual of the decisive five was 1.656 m/s, the fifth 1.797 m/s, and the latest commanded bias 1.65 m/s. At request, integrated commanded bias was 5.49 m; simulated displacement was 5.34 m; reported GPS and nearest SIM position differed by 5.55 m (no receiver-lag correction). These are different quantities. The first scalar-speed check failed: GPS reported only 0.09 m/s. A moving vehicle can counter the bias. Replay therefore checks GPS–SIM separation, not a minimum ramp ground speed. One ramp does not establish a detection floor.
- **Blackout:** only MCU-bound quality was forced to zero for 3 s. No request over 30 low-quality pairs; request on the fifth restored bad pair. SITL still had flow and had already entered LAND. All four outbound streams reconstructed five qualifying bad pairs and 50 consecutive clean pairs before the respective requests. Those counts are host evidence, not per-tick MCU instrumentation.
- **Wire stress:** 90 bursts, each with a CRC error, unsupported header and 13-byte fragment immediately before 8, 16 or 24 valid attitude frames. Offered 5,007 / 8,223 / 11,380 B/s over successive 3 s windows, including normal traffic. Last window ≈98.8% of theoretical 115200 8N1 capacity, not measured pin utilization or FIFO occupancy. The host C++ parser accepted 2,176, with 180 CRC and 106 incompatibility rejects. Removing only the fragments offline gave 2,282 accepts and 90 rejects of each kind. This reproduces the deficit without UART hardware. A length-driven parser can consume the next frame's start inside an unfinished payload. Do not restart on every `0xFD`: it is legal payload data. Test bounded resynchronization against this trace before changing firmware.

## Board gates and limitations

Every steady report checked `rx_ovr`, `tx_ovr`, `ring_ovr`, `dr_late`, `spi_err`, `dma_err` and `sens_err`: all zero. Watchdog kicks and both auxiliary counters advanced across complete interior reports. `tim_dr_us` is a boot maximum, not WCET: 99→99, 99→115, 115→115, 115→115 µs in table order, below the 5,000 µs deadline. No claim that flood caused a timing increase.

**Strict link failed in all cases.** `uart_err` was already 3 before transmission and remained 3. Reopens also showed old board timestamps followed by discontinuities in the first 250 ms of idle. The archive retains these bytes and the gate fails them separately from steady decoding. Do not conflate host attachment corruption, MCU UART flags and parser rejection. A continuous-open control with independent UART capture is needed for electrical attribution.

## Reproduce

From repo root with `.venv` (recorded Python 3.13.5, pymavlink 2.4.50, pyserial 3.5). Replay needs no board. The four recorded verdicts deliberately exit 1. CTest verifies the checker, including negative controls, not mission success.

```sh
.venv/bin/python tools/hil_gate.py docs/bringup/14_flood.jsonl.gz
cmake -S . -B build/hil-Debug -GNinja -DCMAKE_BUILD_TYPE=Debug -DNAVPOD_ENABLE_SANITIZERS=ON
cmake --build build/hil-Debug
ctest --test-dir build/hil-Debug --output-on-failure
```

Live only: stationary board on `/dev/ttyACM0`, no other reader, built `~/ardupilot/build/sitl/bin/arducopter`, instance 17 free. Use a new output directory for each suite. The runner starts and stops only its own simulator. Raw recordings, DataFlash and verdicts stay under `build/`. The compressed event file contains both serial directions, parameters, simulator telemetry, selected DataFlash records and hashes; it does not contain the full BIN.

```sh
run=$(mktemp -d build/hil.XXXXXX) || exit 1
rc=0
for c in step ramp blackout flood; do
  .venv/bin/python -u tools/hil_run.py "$run/$c" "$c" || rc=1
done
(test "$rc" = 0)
```

## Source contract

[EKF sources](https://ardupilot.org/copter/docs/common-ekf-sources.html) · [flow and range](https://ardupilot.org/copter/docs/common-optical-flow-sensor-setup.html) · [SITL](https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html). At the recorded ArduPilot revision:

- `Tools/autotest/arducopter.py` and `vehicle_test_suite.py`: set parameters before startup, verify runtime values, check behavior beyond ACK. `EK3_SRC_OPTIONS=0` avoids fusing all velocity sets.
- `libraries/SITL/SIM_GPS.cpp:587–615`: inject at simulated receiver, not in the MCU copy or vehicle physics. `DRFTALT` and `NOISE` are vertical; enable is `SIM_GPS1_ENABLE`.
- `AP_OpticalFlow_SITL.cpp:89–90` and `GCS_Common.cpp:2995`: compensated fields here are rates. Near level, body velocity ≈ `(rate_y, -rate_x) × range`. Latest range and attitude are not synchronized ground truth; tilt and latency matter.
- `AP_NavEKF3_Logging.cpp:109`: `XKFS.SS` is zero-based active selection per core, not `XKF4.SS`. `EKF_STATUS_REPORT` flags indicate health, not source. `AP_NavEKF3_OptFlowFusion.cpp:724` reports fusion onset, not continuous fusion. Returning to source 1 does not prove sustained GPS fusion or position recovery.
