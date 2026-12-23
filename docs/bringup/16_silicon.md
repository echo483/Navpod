# 16 · v3.5 UART regression on STM32H753

**The original 106-frame deficit did not recur on two byte-matched replays.** This is an aggregate parser-counter result, not proof of per-frame identity on hardware. Both live HIL runs still failed strict validation. No counters were cleared and no failures were waived.

Operator confirmed flash; `ue_first` and `ue_last` present on the wire, `rst_cause=PIN`. One powered board, no cold cycles. Checkout `c2f79c5`, firmware source `4a6bfc3`, local BIN hash in [15](15_uart_rx.md); no flash readback. The board, serial link and stationary sensor acquisition are physical. The aircraft, GPS, optical flow, range and EKF3 are software. ArduCopter `3bcbc4c1`, binary hash and parameter readbacks in the archives.

## Observations in acquisition order

| Recording | Valid offered / MCU counter delta | Result |
|---|---:|---|
| Stationary, 4 s attachment + 30.026 s steady | 0 / 0 | Steady PASS: 5,571 complete frames, no sequence gaps or malformed frames; two prior parser events. |
| [Live flood](16_flood.jsonl.gz) | 2,285 / 2,285 | Strict FAIL: attachment only. Both cores 1→2→1, GUIDED retained, SIM peak 3.17 m. |
| [Live step](16_step.jsonl.gz) | 755 / 755 | Strict FAIL: attachment and navigation. Both cores 1→2→1, but LAND persisted after failsafe cleared. SIM peak 6.56 m. |
| [Original input, continuous VCP](16_exact.jsonl.gz) | 2,282 / 2,282 twice | One initial attachment discontinuity. After lead-in, no host sequence or CRC errors across both trials. Commands 2→1 twice. Recorded ACKs, **not** a new closed loop. |

The flood offered 90 bursts, peaking at 11,380 B/s over a 3 s window (~98.8% of nominal 115200 8N1). Not an analyzer measurement. Fresh runs differ in message count. For the matched comparison, replayed the [v3.4 flood](14_flood.jsonl.gz) `tx` events in order, using the original host times relative to idle. Each replay used the same 372 writes, 99,698 bytes (SHA-256 `9eb0af43cd541bb5e7dfad881705ab73631d63af79867f732f38328e3eb0dde7`). `16_exact` stores zero-based TX indexes, host write-return lag in seconds, phase markers and raw board bytes. Four seconds of lead-in, two 33 s windows, one serial handle. Counter 3,040→5,322→7,604 versus 2,176 accepted on the original board run. Maximum write-return lag 50.34 / 46.01 ms: byte matched, not wire-time matched. The first replay and second are not independent boots.

The flood and step attachments had 99 and 137 malformed bytes respectively, each with one sequence discontinuity and stale board timestamps. Last observed startup errors were within 15 ms of idle start. The existing 250 ms startup split separates those from steady analysis; strict verdicts retain them. MCU `uart_err`, `uart_flags`, `ue_first`, `ue_last` were zero throughout steady reports. Those measure the opposite direction. This does **not** resolve cold-start FE.

## What silicon actually measured

- Steady IMU telemetry 20.00 Hz, magnetometer 39.97 Hz, barometer 24.92 Hz. IMU publication is decimated, not the 200 Hz scheduler. Live flood/step and continuous replay had 65/59/139 complete interior snapshots of 39 keys. Watchdog kicks advanced; no observed late completions, queue overruns, SPI/DMA or auxiliary errors. IMU ring peak one, not a UART queue measurement.
- `tim_dr_us` (TIM2 release to estimator completion) was 99 µs stationary. Reports first showed 106, 108 and 116 µs during flood and 117 µs during recovery. No later increase. 117 µs is 2.34% of the 5 ms deadline, **not** CPU utilization, per-phase latency or WCET. Reports are paced; observation phase does not identify the offending sample.
- Cumulative DWT maxima: DR 32.187 µs, measured ISR regions 7.218 µs, foreground bracket 55.890 µs. The UART drain happens outside that foreground bracket. Neither parser cycles nor backlog are directly measured. The SPI DWT bracket spans possible sleep; it is not wire time.

## Object review and decision

GCC ARM 14.2.1 `-O2`: `main.o` at `navpod_main+0x1db0` loads 264 into r2 before the `memcpy` relocation at `+0x1dce` on successful decode. `USART3_IRQHandler` is 220 bytes; `Parser::recover_suffix` is 1,458 bytes in the ELF and runs in foreground. Symbol size does not measure execution time.

An **unflashed scratch experiment** used 63 supported payload bytes plus two recovery bytes, rejecting schemas larger than storage. The copy fell to 76 bytes and `navpod_main` static frame 2,616→2,248 bytes. Recovery frame 40→48 bytes; ELF text 38,024→38,048 bytes. Not a stack high-water measurement. No production change.

Exploratory desktop Google Benchmark: GCC 14.2 `-O3`, CPU 6, scaling enabled, five repetitions per order, 0.2 s minimum. Reset parser once per trace; expose each accepted frame and parser state. Original flood median CPU µs per trace, production vs scratch: 375.28 vs 344.15; reverse order 374.54 vs 342.08. Clean counterpart 373.08 vs 314.47; reverse 344.58 vs 339.18. Clean effect is order sensitive. Do not extrapolate to Cortex-M7. Scratch fixtures and JSON remain local in `build/v35/`.

**Next measurement:** record peak RX ring depth immediately after ISR publication, and bound the foreground 64-byte drain with DWT. Compare identical traces before trading general message capacity for smaller copies. Preserve the current firmware as the control.

## Offline reproduction

From the repository root with the existing `.venv` and Debug build. The two direct verdicts should exit 1; CTest verifies that the archived failures are detected and checks the matched replay. No serial writes.

```sh
.venv/bin/python tools/hil_gate.py docs/bringup/16_flood.jsonl.gz
.venv/bin/python tools/hil_gate.py docs/bringup/16_step.jsonl.gz
ctest --test-dir build/hil-Debug -R hil_replay --output-on-failure
arm-none-eabi-objdump -drC --disassemble=navpod_main build/uart-parser/main.o
```
