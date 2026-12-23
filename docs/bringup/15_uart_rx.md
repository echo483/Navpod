# 15 · Separate UART framing from MAVLink framing

**At this checkpoint: host-tested only.** See [16](16_silicon.md) for subsequent board measurements. Rollback points: `f4e8d2b` keeps the original [HIL failures](14_closed_loop.md); `922c917` changes USART receive handling only; `4a6bfc3` also changes parser recovery. Neither historical captures nor verdicts were edited.

## USART3: what the old board showed

`uart_flags=2` is FE (framing error). `uart_err` counts observations, not necessarily damaged bytes. Local V3.3 `build/v33-cold-01-attach.raw` and `-03-attach.raw` showed 1→2 between board reports 18.0→18.5 s and 7.5→8.0 s respectively, `rx_frames=0`. These times are relative to TIM2, not power-on or host open. A separate early-open V3.2 capture already showed FE at its first report. See [reset controls](sensor-review.md). On the powered V3.4 bench, three more 3 s opens without application writes showed `uart_err=3`, `uart_flags=2`, `rx_frames=5124` unchanged. The first open included buffered reports from an earlier timestamp. ModemManager was active and udev tagged the VCP as a candidate; neither establishes a probe or its cause.

The old ISR sampled errors once, then queued every FIFO byte. V3.5 reads status before each pop and excludes bytes observed with parity, framing or noise errors. An overrun alone is counted but does not invalidate a queued byte. `uart_err` now counts nonzero status observations inside the drain loop. This can expose more faults than the previous per-interrupt sampling. It does **not** prevent line errors. No startup grace interval, counter clear, baud change or PD9 bias change was added.

`ue_first` / `ue_last` are the first and last UART fault **TIM2 release counts** since startup, not milliseconds. Multiply by the nominal 5 ms period. Zero with a nonzero count includes all pre-TIM2 initialization and the first interval. USART3 preempts TIM2, so an update may be pending. Never spin waiting for TIM2 from this ISR. Confirm both keys before interpreting a new image. The 39-entry paced report must remain complete under load.

## Parser: regression and cost

After a known unsigned frame fails CRC, scan the consumed payload and CRC for an incomplete candidate. Keep one prefix in existing frame storage. Do not deliver a nested complete message or count replayed bytes twice. Unknown envelopes and signed trailers are not searched for payload starts. No recursion or second parser. Additional work is bounded by the supported body length plus CRC and is in the foreground, not the IRQ.

| Recorded host → MCU stream | Original MCU accepts | Candidate host accepts |
|---|---:|---:|
| Step | 752 | 752 |
| Ramp | 875 | 875 |
| Blackout | 812 | 812 |
| Flood (99,698 bytes) | 2,176 | 2,282 |

The new exact-output test failed on the original parser. It now compares the re-encoded accepted stream against **all** intended valid frames in order. Flood replay reported 180 CRC rejects and 91 incompatible headers. These are parser events, not a count of injected faults. The control removing just the 13-byte fragments also accepts 2,282. The gate on the historical MCU run remains red.

**Limit:** the same-length 40-byte ATTITUDE fixture recovers all cuts after a complete header. In a separate `pymavlink` probe with `(sys,comp,seq)=(1,1,0)`, `attitude_encode(123,1,2,3,4,5,6)`, feeding `frame[:cut] + frame` lost the next frame at cuts 3, 4, 6, 7, 8 and 9. A spliced header can look like an unsupported message. Payload markers alone are not a safe reason to abandon a valid envelope. A shorter next packet already fully swallowed by the damaged body is not recovered either. Do not claim lossless recovery for arbitrary damage.

| ARM `-O2` | text | data | bss | `navpod_main` static frame |
|---|---:|---:|---:|---:|
| Baseline | 35,532 | 84 | 4,576 | 2,584 |
| UART only | 35,728 | 84 | 4,584 | 2,616 |
| Both | 38,024 | 84 | 4,584 | 2,616 |

Bytes, not timing. `recover_suffix` has a separate 40-byte compiler frame; these are not stack peaks. Candidate heap-symbol check clean, `.dma_buffer` at `0x30000000`, alignment 32. Local candidate BIN SHA-256 `427280e8c21f592ddf36b01927b51faa97bf33bfb0fe2e437130b215cc606c67`.

```sh
# From repository root; .venv needs pymavlink and pyserial.
cmake -S . -B build/hil-Debug -GNinja -DCMAKE_BUILD_TYPE=Debug -DNAVPOD_ENABLE_SANITIZERS=ON
cmake --build build/hil-Debug && ctest --test-dir build/hil-Debug --output-on-failure
make -C firmware/stm32h753 BUILD=../../build/uart-parser 'CXX=arm-none-eabi-g++ -fstack-usage'
```

**Hardware gate:** first capture a stationary baseline, then contrast a warm reset with VCP held open against cold starts with early and delayed first open. Record board timestamps, reset mask, startup bytes and all FE transitions. Correlate PD9 with a logic analyzer before attributing cause. Repeat the archived flood workload with a new simulator run and check exact offered/accepted counts, watchdog, reporting cadence, queue and peripheral counters and release latency. No Kalman or navigation tuning in this change.
