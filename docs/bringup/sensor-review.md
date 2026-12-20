# NavPod sensor bench review

## V3.3 gyro startup calibration — bench-validated stationary baseline

**Decision:** Promoted as the V3.3 stationary acquisition + gyro-startup baseline (not a flight-ready navigation claim; no physical magnetic fusion, no watchdog yet). Cold-start yaw drift dropped from **+70.155°/min (+352.0° / 5 min)** in V3.2 to **−0.444°/min (~2.18° span / 5 min)** in V3.3, inside the proposed ≤5° / 5 min (≤1°/min) stationary bench budget.

- **Firmware:** NUCLEO-H753ZI, 64 MHz HSI, `arm-none-eabi-g++` 14.2.1 `-O2`, zero heap, `.dma_buffer` in `RAM_D2` (`0x30000000`), local binary SHA-256 `ea3ea41a910033ea0a0af0bb561316e530df3bfa4f55474dcd94a8209dbd06de` (`text/data/bss = 34676/84/4576`).
- **Startup gate (`core/gyro_calibration.hpp`):** Runs before TIM2/DMA/estimator start. Polls `STATUS_REG` (`0x1E`, `GDA|XLDA`) and drains the 12-byte BDU burst every ~5 ms (700 polls max per attempt): 50 settling drains (~250 ms), 400 fresh paired samples for Welford mean/variance fit (~2.0 s), and 200 disjoint fresh paired samples for holdout verification (~1.0 s).
- **Acceptance gates:** Gravity norm in `[8.8, 10.8]` m/s², gyro magnitude ≤4°/s, per-sample deviation ≤1.0°/s (gyro) / 0.5 m/s² (accel), nonzero per-axis variance (frozen check), window SD ≤0.20°/s (gyro) / 0.08 m/s² (accel), holdout accel mean shift ≤0.05 m/s² (~0.3° tilt), holdout max gyro residual `gc_check` ≤0.04°/s. Bias commits only on pass; prior bias preserved on failure; 3 failures latch red/yellow LED + `gc_fail` (`1` transport, `2` not ready, `3` motion, `4` frozen, `5` unstable) until manual reset.
- **Telemetry:** 36 `NAMED_VALUE_FLOAT` keys per 500 ms snapshot (35 fixed V3.2 metrics + 1 of 10 rotating `gc_*` diagnostics: `gc_bx`, `gc_by`, `gc_bz`, `gc_check`, `gc_rz`, `gc_oldz`, `gc_peakz`, `gc_ready`, `gc_skip`, `gc_retry`; rates in FRD °/s, full cycle every 5 s). Banner: `NAVPOD: CAL DONE - TIM2 200Hz SENSOR V3.3`.

### V3.3 matched reset trials (30 s steady each)

| Trial | `bmp_boot` | `gc_ready` | `gc_peakz` (°/s) | `gc_oldz` (°/s) | `gc_bz` (°/s) | `gc_check` (°/s) | Yaw slope (°/min) | Strict replay |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `v33-flash-01` | `33→33` | 0 | 0.805 | −0.637 | −0.638 | 0.0113 | +0.261 | `uart_err=1` (FE) |
| `v33-cold-01` | `00→33` | 1 | 394.730 | −1.802 | −0.634 | 0.0137 | −0.026 | `uart_err=2` (FE) |
| `v33-cold-02` | `00→33` | 1 | 395.780 | −1.817 | −0.638 | 0.0110 | +0.131 | `uart_err=2` (FE) |
| `v33-cold-03` | `00→33` | 1 | 397.005 | −1.808 | −0.632 | 0.0055 | +0.017 | `uart_err=2` (FE) |
| `v33-warm-01` | `33→33` | 0 | 0.735 | −0.635 | −0.636 | 0.0145 | +0.255 | **PASS** |
| `v33-warm-02` | `33→33` | 0 | 0.770 | −0.626 | −0.627 | 0.0036 | −0.333 | **PASS** |
| `v33-warm-03` | `33→33` | 0 | 0.770 | −0.629 | −0.629 | 0.0270 | −0.086 | **PASS** |

Every cold boot showed `gc_ready=1` (poll 0 not ready) and a `~395–397°/s` Z-axis startup transient in the discarded window, shifting the unfiltered 400-poll shadow average `gc_oldz` by `−1.17°/s` (`≈ −70°/min`, directly explaining V3.2's cold-start yaw drift). All trials had `gc_skip=0`, `gc_retry=0`, all 10 `gc_*` keys constant in exact rotation order, and `sens_state=0x111`.

### V3.3 5-minute cold still baseline (`v33-stationary-01`)

Cold power-on (`bmp_boot=0x003300`), 4 s attach + 300 s steady (`ms=20500..321500`, 53,868 complete frames, `bad_data=0`, `seq_gaps=0`, `invalid_samples=0`; steady SHA-256 `9ba759ba1020c3c88bcb7d1f410d12ca14f80d221559c6ae92a68adde3dffe77`, local `build/v33-stationary-01-{attach,steady,aligned}.raw`).

- **Calibration:** `gc_bx=+0.174°/s`, `gc_by=+0.409°/s`, `gc_bz=-0.638°/s`, `gc_check=0.0194°/s`, `gc_rz=-0.0138°/s`, `gc_oldz=-1.810°/s`, `gc_peakz=396.935°/s`, `gc_ready=1`, `gc_skip=0`, `gc_retry=0`.
- **Drift vs V3.2:** Mean corrected `gyro_z = −0.000141 rad/s` (SD `0.001116`, vs V3.2 `+0.02036 rad/s` — **144× reduction**). Unwrapped yaw OLS slope **`−0.444°/min`** (resid SD `0.020°`, min `−2.267°` to max `−0.089°`, ~2.18° span over 5 min vs V3.2's `+352.001°`). Roll `−0.840°` (SD `0.0057°`), pitch `+1.123°` (SD `0.0058°`).
- **Timing & integrity:** `sens_state=0x111` (602/602), IMU `20.000 Hz` (6,022), mag `39.972 Hz` (12,035), baro `24.925 Hz` (7,506). `tim_dr_us=99 µs`, `dr_avg_us=25.19 µs`, `dr_wcet_us=32.27 µs`, `sens_max=1,223 µs`, `ring_hwm=1`, zero late/skip/DMA/SPI/I²C/ring errors. Strict replay failed **only** on the documented cold-boot MCU RX FE (`uart_err=2`, `uart_flags=2`, constant across all 602 reports).

## V3.2 stationary baseline — acquisition works, yaw is unreliable

**Decision:** Keep this as a measured acquisition baseline, not a navigation release. The three sensor streams met their timing and freshness checks. Strict replay failed on the existing MCU UART framing counter. Independently, gyro-only yaw moved almost a full turn on the stationary bench. Fresh data can still be biased.

NUCLEO-H753ZI, 64 MHz HSI, `arm-none-eabi-g++` 14.2.1 `-O2`, local binary SHA-256 `3e72c08d09ff4bdbdf404dffd851fac639332075a4030f3ca48bb9ea44403720` (working tree based on `3575015`, not a hash reported by the MCU). One cold-start session, nominally still, no deliberate motion or inbound HIL workload. Separate from the six reset trials; no independent motion reference. A 4.031 s attachment period preceded 300.002 s of host recording. ATTITUDE timestamps span 301.05 s on the nominal board clock. Rates and trends below use device timestamps, not host arrival times.

| Export | Samples | Hz | Median / p99 / max gap (ms) |
|---|---:|---:|---:|
| IMU (decimated from 200 Hz) | 6,022 | 20.000 | 50 / 50 / 50 |
| LIS3MDL | 12,030 | 39.958 | 20.001 / 40.001 / 40.003 |
| BMP388 | 7,503 | 24.920 | 40 / 40.006 / 60.003 |

**Timing and integrity.** Across 603 `sens_state` observations, every value was `0x111`. The stream contained 602 full 35-key snapshots and one partial boundary snapshot. No reported late DR completions, missed auxiliary slots, I²C failures, SPI/DMA errors or ring overruns. IMU ring peak: one. Timer release to DR completion peaked at 98 µs (1.96% of the 5 ms period, **not** CPU load). Last reported cumulative DR mean 24.477 µs, observed DR maximum 32.281 µs; auxiliary slot peak 1,223 µs outside that bracket. These lifetime maxima include startup, not a WCET proof. DWT brackets spanning sleep are not physical SPI transaction durations.

**Link.** 2,733,568 steady bytes, about 9,112 B/s or 79.1% of nominal 115200 8N1 TX capacity. Carried 44 bytes across the file boundary; excluded 39 trailing bytes. 53,257 complete frames, zero in-window parser errors, invalid samples or sequence gaps. One parser event in the separate attachment period. MCU RX `uart_err=2` throughout 602 reports with FE set; `rx_frames=0`. The steady channel was not a test of command reception.

| Quantity | Mean | Sample SD | Fitted change/min | Detrended SD |
|---|---:|---:|---:|---:|
| Acceleration norm (m/s²) | 9.8492 | 0.0103 | +0.00021 | 0.0103 |
| Gyro Z (rad/s) | +0.02036 | 0.00110 | +0.000008 | 0.00110 |
| Magnetic norm (µT) | 126.14 | 0.47 | −0.152 | 0.416 |
| Pressure (Pa) | 99,361.04 | 3.29 | −1.409 | 2.58 |
| Boot-relative height (m) | 0.440 | 0.192 | +0.119 | 0.082 |
| Roll (°) | −0.860 | 0.0068 | −0.00055 | 0.0067 |
| Pitch (°) | +1.173 | 0.0059 | −0.00049 | 0.0058 |

Norm per sample; SD uses n−1; ordinary least squares vs MCU time; nearest-rank p99. No outlier removal. Scatter is not accuracy. Height is the 2 Hz filtered pressure estimate. Pressure and height are not independent measurements. No magnetometer calibration or heading correction (`mag_used=0`).

### Cold-start yaw finding

Unwrapped yaw advanced **352.001°** (fit +70.155°/min). The average Euler yaw rate computed from the exported body rates and tilt was +70.20°/min, consistent with propagation of the gyro signal rather than a plotting wrap. These are related data, not independent heading truth. Replaying the original nominally stationary reset windows gave the following fitted yaw slopes:

| Reset | 01 | 02 | 03 |
|---|---:|---:|---:|
| Cold (°/min) | +71.422 | +70.664 | +71.748 |
| Warm (°/min) | −0.125 | +0.285 | +0.034 |

The driver subtracts the average of 400 successful boot reads. Neither fresh gyro outputs nor stationarity is verified for each calibration sample. The first calibration burst follows configuration immediately. [ST ISM330DHCX](https://www.st.com/resource/en/datasheet/ism330dhcx.pdf) documents `STATUS_REG.GDA` and a typical 35 ms turn-on time. Neither that figure nor the reset correlation establishes cause. Next comparison: keep the fixture fixed, log the uncorrected startup rates, readiness and chosen bias, then compare a separate validation window on cold and warm starts. Do not tune the estimator to conceal this residual.

**Evidence:** Local `build/v32-stationary-01-{attach,steady}.raw`, steady SHA-256 `65c2d697c5bc054da238100ce037d09160522cfea6e0563beb00bfa877dc8fa8`; contiguous aligned SHA-256 `9d19d8fd1f4438b9fdebbd30992cdcecb5a6218a7999630b55554e0c819f6513`. Raw captures are outside Git. See [replay procedure](#acceptance) and [reset history](#reset-results).

## Historical baseline — ID probe only

The board running the ID-probe image produced `build/before.raw` (local, ignored; SHA-256 `93a5dd673353872889932fcead651fd307a0bc51f6851cb930f06a58740bec36`). This is not a run of the sensor candidate. The firmware commit on silicon was not independently identified.

- 66,064 bytes: 602 ATTITUDE, 61 HEARTBEAT, 1,451 NAMED_VALUE_FLOAT. All 2,114 complete frames decoded, no sequence gaps. One trailing `FD` starts an unfinished frame at capture cutoff. No HIGHRES_IMU was expected.
- All 60 `uart_err` reports read 2, from 17,500 through 47,000 ms device time. This is a cumulative MCU receive-side ISR count. It did not increase during the observed reports. BAD_DATA measures host parser events on the opposite direction. Neither the source of those two events nor the earlier 60 BAD_DATA events can be recovered from this clean run.
- Release to DR max 96 µs; consumer max 50.64 µs; IMU ring peak 1. Zero late completions, ring drops, SPI or DMA errors reported. Not a loaded HIL measurement or WCET guarantee.

## Acquisition and measurement boundaries

- Boot requires 400 successful SPI reads per calibration batch. An incomplete batch retries before TIM2 starts. This checks transfers, not stationarity. Leave the board still during boot and for several seconds afterward.
- IMU runs at 200 Hz; HIGHRES_IMU exports a 20 Hz subset. BMP388 and LIS3MDL are polled in alternating slots at 50 polls/s each. Device ODRs are 25 and 40 Hz. Counters count fresh reads, not hardware conversions. Timestamps are read completion for I2C, not conversion times. A late slot is dropped, not replayed. `sens_skip` counts missed slots on consumed packets, not missing IMU packets.
- `core/bench_sensors.hpp` averages 25 startup pressure observations. A gap above 200 ms restarts warmup. A first-order pressure filter and a linearized hydrostatic approximation produce local displacement in metres, positive up. This is not sea-level altitude, height above ground or an inertial vertical filter. `rel_alt_m` is NaN when warming up or stale. DR uses down-positive sign; its flow-valid flag is not altitude validity. Before combining with physical ranging, reconcile the two origins.
- `mag_used` stays zero until `kMagCalibration` is supplied. Capture rotations with the pod in its final mounting. Measure the chip-to-body orientation and hard/soft iron correction; check a separate rotation for field-norm consistency and correct yaw sign through tilt. A field-norm gate alone cannot prove heading accuracy. The estimator computes magnetic, not true, heading. No magnetic-heading claim yet.
- `uart_flags` ORs received PE/FE/NE/ORE bits (1/2/4/8) since boot. Compare first and last `uart_err` and note that multiple conditions may share one interrupt. `sens_max` includes enqueue but not the asynchronous wire time. Timing and counts are snapshots paced over the next report period.

## V3.2 initialization and freshness checks

[BMP388 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp388-ds001.pdf) §3.3.4: a pending mode change can cause subsequent mode commands to be ignored. Table 22 gives 12.48 ms maximum conversion time for our 4×/1× configuration. Before TIM2 starts, read PWR_CTRL. If active, request sleep, wait 15 ms once, then require sleep readback. This margin is specific to our settings, not arbitrary inherited oversampling. Verify normal mode, channel enables, OSR, ODR and ERR_REG; fail closed on mismatch. No runtime reconfiguration. The delayed-transition mock failed before the fix and passed afterward. The older firmware did not read back power state, so the precise cause of the earlier stalls remains an inference.

- `bmp_boot`: initial PWR_CTRL, final PWR_CTRL, ERR_REG flags as three bytes, high to low (`FF` unread). Expect `00→33` after power-on or `33→33` when resetting while active, errors zero. `bmp_init`: 1 timeout (including sleep check), 5 config mismatch, 6 device error. `i2c_last` records only transport errors.
- `sens_state`: low to high nibbles IMU, pressure, mag. Each is 0 starting, 1 healthy, 2 stale, 3 init failed, plus bit 2 for a missed freshness deadline since boot. Limits: 20/200/125 ms respectively, inclusive. Health is derived from accepted sample times; startup counts from TIM2 start. It tests stream liveness, not sensor accuracy or conversion uniqueness. The IMU must pass the existing boot/calibration gate before telemetry starts. Auxiliary slots still depend on IMU packets. No automatic restart or flight-mode action.
- 35 metrics per 500 ms snapshot, paced at alternating 10/15 ms intervals. `--require-health` includes `--check-sensors` and requires the new fields plus `sens_state=0x111` (273). Preserve attachment bytes and parser state across window boundaries. Do not combine boot epochs. Reject stale streams even if init and transport counters are clean.
- Original plan (reduced to three each during testing): five cold starts and five MCU-only resets from confirmed streaming operation, one file per boot. Record starting mode, all three rates, largest gaps, faults, timing and link integrity. Count resets from stalled operation separately. A clean reset is not proof of automatic in-flight recovery.

## Acceptance

Keep the assembly stationary. Use a fresh filename per boot. Capture attachment and steady data without closing the port; opening a second port can introduce a discontinuity. Here is the five-minute method, from the repository root with the README Python dependencies installed:

```bash
mkdir -p build
.venv/bin/python - <<'PY'
import serial, time
with serial.Serial('/dev/ttyACM0', 115200, timeout=0.1, exclusive=True) as port:
    for phase, duration in [('attach', 4), ('steady', 300)]:
        with open(f'build/test-{phase}.raw', 'xb') as out:
            start = time.monotonic()
            while time.monotonic() - start < duration:
                out.write(port.read(256))
            print(phase, time.monotonic() - start, out.tell())
PY
.venv/bin/python tools/stationary.py build/test-steady.raw --prior build/test-attach.raw --aligned build/test-aligned.raw
.venv/bin/python tools/mav_monitor.py --require-health --replay build/test-aligned.raw
```

`stationary.py` reports attachment parser events separately. It requires complete frames to be byte-for-byte contiguous, with source `(1,191)`, no internal CRC/sequence errors and 35 metrics per interior snapshot at 500 ms intervals. It rejects incomplete streams, missing counter progress and changes in health or boot state. It prints the statistics even if the final screen fails on a pre-existing UART error. A standalone aligned file can be analyzed without `--prior` or `--aligned`.

The optional screen requires all three streams spanning at least 5 s, average rates within 10% of nominal and no gaps above 200 ms in device time, zero reported errors/skips, valid initialization and finite final relative height. It also fails on any BAD_DATA, sequence discontinuity or invalid sample. A partial tail at capture cutoff is reported separately. These are initial screening limits, not sensor specifications. Compare `tim_dr_us`, `dr_late`, `e2e_max_us`, `sens_max` and ring peak with the baseline. Repeat under load before replacing historical timing claims.

First record stationary noise. Then lift and return the pod, checking pressure decreases and relative height increases. Rotate separately and check individual field components and norm. Do not infer yaw accuracy from changing components. Keep raw evidence before any tuning.

Host checks: CTest with ASan/UBSan and separate Release builds; `sensor_wire` uses repo `.venv` and the real C++ encoder. Synthetic tests validate math and parser behavior, not physical calibration or recovery timing. Static analysis also flagged the existing linker-boundary pointer comparisons in `startup.cpp`; these depend on the target linker layout. Startup code was left unchanged for this bench comparison. No loaded SITL rerun, independent trace of the sleep transition or deliberate physical fault injection on V3.2.

## Investigation history

### Stationary V3-01 — failed magnetometer acquisition

Local evidence only, not a three-sensor pass. `build/stationary-v3-01.raw` (SHA-256 `481e41dd6a3ea15a9dff941a65d371fb026861cc4844020927831bf078987c18`); reviewed local binary `b0b52554ed5e82aa8fcbaeceebdb8cfa906119e346b03c83517d8e2ab7104c07` (uncommitted; image hash not reported by target). Replay with `.venv/bin/python tools/mav_monitor.py --replay build/stationary-v3-01.raw --check-sensors` from the repo root. Expect a nonzero exit.

- 7,886 complete frames, no CRC or sequence errors; 27-byte partial tail. IMU telemetry 20.000 Hz (1,204), barometer 24.917 Hz (1,501), magnetometer absent. Boot maxima remained 96 µs release-to-DR and 1,223 µs auxiliary work; zero late completions or skipped slots. Missing mag traffic means this is not the full-load case.
- Pressure SD 2.69 Pa. Filtered boot-relative height at 2 Hz: SD 8.82 cm, fitted trend +16.06 cm/min, residual SD 7.49 cm (120 reports, least-squares line against MCU time, sample SD throughout). Not accuracy or long-term drift.
- `mag_init=0` means the ID/configuration transactions succeeded. `mag_n=0` rules out calibration alone. From 160.0 to 219.5 s, `sens_err` increased 8,000 → 10,975, exactly +25 in all 119 half-second intervals. This matches the 50 Hz mag poll cadence; the shared counter cannot identify device, transaction or fault type. Capture I2C1 before changing firmware. Check status read at 0x27, bit 3, and whether the 0xA8 burst follows at 7-bit address 0x1C.

### I²C1 runtime trace — address NACK isolated

`build/i2c-mag-01.sr` (local; SHA-256 `d3f60b408c44495fa50865d0fc0128f64ab14fcf0bda7cb183cdb87beae27e2f`), D0 SCL / D1 SDA, 12 MS/s, 500 ms. Reproduce with `sigrok-cli -i build/i2c-mag-01.sr -P i2c:scl=D0:sda=D1 -A i2c=address-read:address-write:data-read:data-write:ack:nack:start:repeat-start:stop --protocol-decoder-samplenum`.

All 25 attempts at 0x1C stopped after the write address was NACKed. First example: samples 214444–215640. Independently sampling SDA on the first nine SCL rising edges of each transaction gave `00111000 1` (25) versus `11101110 0` (37). The BMP388 completed 25 status and 12 six-byte reads; the controller NACK on each final data byte is normal. Mean address-clock rate ~104.9 kHz, not exactly the nominal 100 kHz. No mag register index reached the wire in this trace. Capture boot before changing configuration; this trace does not distinguish address selection, interface state or an electrical issue.

### Warm-reset trace — failure before WHO_AM_I

`build/i2c-boot-01.sr` (local; SHA-256 `5fbf8ecb48f4a2574c82a86b6081e3552d333352c73126d0e3318fc0a8f0a55a`), same decoder and channels, 4 MS/s for 8 s. Twelve 0x1C address NACKs precede the reset gap. BMP388 initialization resumes at ~2.454 s, including the 0x50 ID read. At sample 9,830,493 (2.45762325 s) the sole post-reset mag attempt sends `0x38` (0x1C write); SDA is high on clock nine at sample 9,830,836. STOP follows without a register index. No mag configuration writes occur on this boot. The failed init suppresses subsequent mag polls by design. No transaction tested 0x1E. A reset of the MCU does not prove that the breakout lost power; compare a cold start before attributing the failure to a configuration change.

### Cold start — loss after configuration

`build/i2c-cold-01.sr` (local; SHA-256 `97de456e037f5efa40b7ce296e65f205e797af57d3148374b42f2b71d09b61ae`), D0 SCL/D1 SDA, 4 MS/s, 12 s. At 7.1250475 s, 0x1C answered WHO_AM_I (0x0F) with 0x3D. All six writes (hex register:value `22:03 20:78 21:00 23:0C 24:40 22:00`) received address, register and data ACKs. Last STOP 7.12707925 s; first failed address START 7.1371385 s. All 245 runtime address attempts at 0x1C NACKed. The 10.05925 ms interval bounds observation, not the instant of failure. No 0x1E test in this recording. An ACK is not register readback.

Next experiment: isolated MAG TRACE D1 (not production). Read identity at both valid addresses, check register contents at 0x1C after each write, and stop configuration on failed verification. Extra transactions and pauses change timing; a pass would require a minimal follow-up test.

### D1 — address transition observed, cause not yet verified

`build/i2c-stages-01.sr` (local SHA-256 `97680d9da2af44046b65a8961c7578faeb2de1237837686a28bc5eb043af2a82`), D0 SCL / D1 SDA, 4 MS/s. FX2 delivered 164,502,016 samples (41.126 s of 45 s requested). The staged sequence is present. D1 is a diagnostic image, not the production build.

All five pre-conversion settings read back correctly at 0x1C in three rounds each. Relative to STOP of `22:00` (sample 105909720), WHO_AM_I at +0.998 ms returned 0x3D at 0x1C and 0x1E NACKed; CTRL_REG3 read back 0x00. At +16.800 ms and +52.145 ms 0x1C NACKed, while 0x1E returned 0x3D both times (raw byte sequence 3C ACK, 0F ACK, repeated START, 3D ACK, 3D NACK). D1 intentionally stops when 0x1C fails. No measurement data read at 0x1E yet.

[Adafruit PCB](https://github.com/adafruit/Adafruit-LIS3MDL-PCB) routes DRDY and SDO/SA1 to adjacent JP1 pins 2 and 3, with R2 (10 kΩ) pulling SDO low. Check for unintended coupling before attempting software address switching. D0/D1 alone cannot establish the pin voltages.

### D1 four-channel cold boot — transient address selection

`build/i2c-pins-01.sr` (local SHA-256 `d519602887c96f0d5481bbd45b783c863129def834bea7fd0ebfc07cf9cf982a`), D0 SCL, D1 SDA, D2 DRDY, D3 DO/SA1. 159,284,224 samples at 4 MS/s (39.821056 s delivered of 45 s requested). Times relative to CTRL_REG3=0 STOP at sample 44,318,310:

- +0.997 ms: 0x1C returns 0x3D. +6.5345 ms: D2 and D3 rise within one sample. D3 is high for 10.257 ms and falls on the next START, while D2 stays high.
- +16.7915 ms: 0x1C NACK. 0x1E ACKs the write address and 0x0F pointer, then NACKs the read address. No identity byte returned at 0x1E in this run.
- +52.03525 ms: 0x1C returns 0x3D again; 0x1E NACKs. D1 retains the earlier failed check and skips runtime mag reads.

The two pins did not stay tied. The digital capture alone cannot distinguish weak bias from probe loading. Digital thresholds are not voltage measurements.

### DO/AD1 grounded — first successful D1 capture

The isolated pull-down measured approximately 10 kΩ. [Adafruit documents erratic address selection on some boards](https://learn.adafruit.com/lis3mdl-triple-axis-magnetometer/pinouts) even with the nominal resistor. For this I²C wiring, leave the AD1-to-3V3 jumper open and tie DO/AD1 to GND for 0x1C. Do not use this strap for SPI output.

`build/d1-ground-01.raw` (local SHA-256 `6c85e48246543d796a33dfd0b51fbd06ec8346846d90f4b7e744329a987f2199`): 601 mag samples at 40 Hz, 375 baro at 24.9 Hz, 301 IMU at 20 Hz. No sequence gaps or sensor faults. One pre-sync bad prefix; `uart_err` stayed at 2 so strict acceptance failed. Mean raw magnetic magnitude 153 µT; not calibrated heading. One diagnostic boot only, not production repeatability evidence.

### V3.1 production candidate

`i2c_last` latches the most recent failed register request (zero until failure). Bit 23 indicates read, bits 22:16 address, 15:8 requested subaddress, 7:0 BusStatus. The monitor decodes it. A NACK does not prove the subaddress reached the wire. Keep `sens_err` for runtime faults and invalid samples, and check both init results separately. Confirm the new metric appears before comparing cold and warm boots.

### V3.1 post-flash smoke test — failed pressure freshness

First two attachments contained board-time jumps; do not pool their rates. On a single open port, record 4 s of attachment traffic separately, then 30 s. Replay `build/v31-steady-01.raw` (SHA-256 `58b5d82dcef08c0caf1a8bdc8d6c113b3264a107b0e92f7b16456afa4777ea0f`) with `--check-sensors`: 602 IMU at 20 Hz, 1,205 mag at 39.97 Hz, zero pressure; one partial prefix, zero sequence gaps. Retaining parser state from `build/v31-attach-01.raw` also completes one boundary IMU frame. Across 60 reports (312.5–342 s), `bmp_n` stayed at 2, height NaN, `bmp_init`, `i2c_last`, `sens_err`, `sens_skip` all zero. Observed `tim_dr_us=94`, `dr_late=0` under reduced load. Compare a true cold boot against MCU-only resets before attributing this to mode-transition timing. A successful bus transaction is not a freshness check.

### V3.1 cold 01 — pressure restored; strict UART gate failed

Same image, sensor power cycled. Keep parser state across local `build/v31-cold-01-{attach,steady}.raw` (4 s + 30 s; steady SHA-256 `a532fed5f2ccea90b7fb0d55fe60410882d9e11050bdd88e0ee26b9327f48da8`). No bad data or sequence gaps across the joined stream. A standalone steady replay starts mid-frame. Steady: 603 IMU (20 Hz), 1,204 mag (39.99 Hz), 751 pressure (24.92 Hz). At MCU 17–46.5 s `bmp_n` 423→1158, `mag_n` 679→1859, `uart_err` 2→2, `uart_flags` 2; no missed slots, sensor faults or late DR completions. Observed timer-to-DR peak 94 µs. Sample SD: pressure 3.04 Pa, relative height 8.50 cm (60 reports). One successful sensor start does not establish a warm-reset cause.

### V3.1 warm 01 — pressure stall reproduced

MCU RESET with sensors powered after cold 01. Attachment includes an old report (47 s, `bmp_n=1171`), a CRC discontinuity, then the new boot (6.5 s, `bmp_n=2`). Exclude that 4 s attachment phase. Retaining parser state into the 30 s steady window yields 602 IMU, 1,205 mag, zero pressure frames, no sequence gaps. Across 60 reports at 10.5–40 s, `bmp_n` stayed at 2 while `mag_n` rose 420→1599. `bmp_init`, `i2c_last`, `sens_err`, `sens_skip` and `uart_err` stayed zero; height unavailable. Same symptom as post-flash, not proof of a specific register state. Local `build/v31-warm-01-steady.raw` SHA-256 `3d18f47d81824adb5041140eb423809abcb07c575fea40244bca7f70997ecd9d`.

### V3.1 warm 02 — pressure resumed without cycling sensor power

RESET after warm 01 stall. `build/v31-warm-02-steady.raw` SHA-256 `249cfb4bb21ef178e7b58e974eedbef552cd35a6572319cd57044567497c0f75`. First 4 s attachment had parser errors; steady file alone starts mid-frame. Carry parser state across the file boundary: 5,209 complete frames in the 30 s window, no bad data or sequence gaps, 603 IMU, 1,205 mag, 750 pressure. Strict replay of these complete frames passed. At MCU 9.5–39 s `bmp_n` increased 236→971, `mag_n` 380→1559; no reported bus faults or skipped slots. Reset from a stalled stream is distinct from reset during active conversion; the prior power mode was not measured.

## V3.2 post-flash 01 — active start, UART gate open

Local binary SHA-256 `3e72c08d09ff4bdbdf404dffd851fac639332075a4030f3ca48bb9ea44403720`. `build/v32-flash-01-steady.raw` SHA-256 `7109ce51d998e681b9d4370cdf571995b79928c0956896c1da1a4d6dce574eee`. Carry the last 19 bytes from the 4 s attachment into the 30 s window and exclude 33 trailing partial bytes. Replay the contiguous slice with `tools/mav_monitor.py --replay build/v32-flash-01-aligned.raw --require-health`: 5,332 frames, no gaps or malformed frames, strict failure only `uart_err` (1 throughout 61 reports; FE set). Initial attachment had a partial prefix. All 60 health snapshots `0x111`; BMP388 initial/final power `33→33`, ERR_REG zero. IMU/mag/pressure 20.00/39.97/24.93 Hz, timer-to-DR peak 97 µs, no late completions. Readbacks support active-start recovery, not an independent wire trace. Exclude reflash from reset counts; no deliberate sensor outage tested here.

## Reset results

V3.2 acquisition 6/6, strict acceptance 3/6.

Scope reduced from five to three per condition after Warm 03. Same image as post-flash 01; reflash excluded. Warm: MCU reset while streaming. Cold: remove board and sensor power for 10 s. Each run: one serial session, 4 s attachment excluded, then 30 s steady. Preserve parser state and verify aligned bytes are a contiguous slice of the originals. Replay each local `build/v32-{warm,cold}-0{1,2,3}-aligned.raw` with `--require-health`.

| Boot | BMP power | Frames by run | Peak release→DR (µs) | MCU UART errors | Strict |
|---|---|---|---|---|---|
| Warm | 33→33 | 5326 / 5331 / 5332 | 97 / 97 / 97 | 0 throughout | 3/3 |
| Cold | 00→33 | 5327 / 5327 / 5332 | 97 / 98 / 98 | 2 throughout, FE set | 0/3 |

31,975 steady frames, no sequence gaps within runs. All observed states `0x111`, BMP error register zero. IMU 3,613 publications, mag 7,222, pressure 4,507. No late DR completions, skipped slots or reported bus/queue faults. Peak is observed, not a bound. Cold MCU RX framing errors predate the first steady report; cause not established. Separate from host attachment parser events. No deliberate fault injection on silicon in this series.

**UART follow-up (same image).** The attachment windows narrow the *second* FE event: `uart_err` 1→2 between MCU reports 11.0–11.5, 10.5–11.0 and 8.5–9.0 s on Cold 01–03. Post-flash 01 went 0→1 at 72.5–73.0 s. Four subsequent 5 s port reopens on Cold 03 stayed at 2 even with host-side prefix/CRC errors on attachment. These are board snapshot intervals, not timestamps of host open or proof of the electrical cause. Separate first USB setup from ordinary reopen; preserve the strict UART gate.

**Early-open control.** `build/v32-uart-first-01.raw` (local SHA-256 `dfa33c678df475a2e74a3e4d5d13ebc302017875e4cc72e1b90f1a265f8ca50b`): opened 20.85 ms after host device detection, not after power-on. From sequence zero, 2,805 intact frames including the boot banner; FE already set at first report, `uart_err=1` for 31 reports and unchanged on reopen. Timing relative to USB enumeration is a lead, not an electrical diagnosis. V3.2 counts ISR observations of error flags, not necessarily individual rejected bytes. RX bytes are still queued; use CRC-checked messages and investigate flagged input before relying on control traffic.