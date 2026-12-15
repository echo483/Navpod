# 11 · STM32H753 under live ArduCopter telemetry load

**Question:** Can the existing 200 Hz sensor loop service incoming MAVLink ATTITUDE traffic while transmitting its own telemetry without increasing the observed 93 µs release-to-estimator maximum, accumulating queue backlog or reporting missed deadlines?

**Result:** Yes for this 90 s bench run. The host forwarded 1,798 live frames. The board parser counter increased by 1,798. No reported UART, SPI, DMA, queue or late-completion errors. The IMU queue peaked at one. The ISR bracket maximum did increase. No claim about saturation, flight performance, or a hard worst-case bound.

## Method

NavPod `2c07ed1`, NUCLEO-H753ZI + physical ISM330DHCX; local ArduPilot checkout `3bcbc4c117` (not an attestation of the simulator binary), pymavlink 2.4.50 and pyserial 3.5. ArduCopter SITL over local TCP 5760 → Python → STM32 USART3 at 115200 baud. The MCU continued to transmit attitude and diagnostics. The bridge requested simulated attitude rates only; all four interval requests were accepted. No MCU commands were forwarded to SITL. This measures concurrent serial processing, not navigation accuracy, GPS/flow processing, or closed-loop failover.

| Phase | Duration | Frames sent | Board RX/s, interior | Cumulative ISR max at end of interior (µs) | Cumulative release max (µs) |
|---|---:|---:|---:|---:|---:|
| Idle | 15 s | 0 | 0 | 5.234 | 93 |
| 10 Hz | 30 s | 299 | 10.00 | 5.953 | 93 |
| 50 Hz | 30 s | 1,499 | 50.01 | 5.953 | 93 |
| Cooldown | 15 s | 0 | 0 | 5.953 | 93 |

Within each active phase the simulator timestamps advanced by exactly 100 ms and 20 ms respectively. These are source timestamps, not UART arrival jitter. Rates use host monotonic time and board counter deltas, excluding one second at each phase boundary. The 50 Hz input consumes at most about 17.4% of the receive line at 40 bytes per unsigned ATTITUDE frame, 8N1. This is moderate traffic, not saturation.

The host initially read buffered data (board timestamps jumped from 57,500 to 1,211,000 ms). All 19 parser `Bad prefix` events preceded the two-second warmup cutoff; none followed. The archive retains the startup data. After the cutoff, 177 usable reports spanned 176 consecutive 500 ms board intervals. Host parser events and MCU receive errors measure opposite directions.

The ISR bracket maximum rose from 5.234 to 5.953 µs and the foreground maximum from 51.296 to 52.703 µs during 10 Hz traffic. Neither set another record at 50 Hz. This does not establish causation. `dr_wcet_us` stayed at 30.609 µs. Firmware maxima accumulate from boot; the 93 µs record predates the run, so this experiment establishes that it was not exceeded, not that each phase reached it. No per-sample latency distribution can be recovered from these reports.

## Reproduce

From the project root, replay the [raw JSONL archive](11_hil_telemetry.jsonl.gz) without hardware:

```sh
.venv/bin/python tools/hil_summary.py docs/bringup/11_hil_telemetry.jsonl.gz
```

With local ArduCopter SITL listening on TCP 5760 and the board already running, close other serial monitors. Use a new filename for every capture:

```sh
.venv/bin/python -u tools/hil_telemetry.py build/11_repeat.jsonl
.venv/bin/python tools/hil_summary.py build/11_repeat.jsonl
```

## Reset and reversed load order

After a board reset, repeat with `--reverse` before the output filename (50 Hz then 10 Hz). The second raw log stays in `build/11_hil_reverse.jsonl` locally, not in Git. SHA-256: `7483986b2def1062e4a780304eb0130b359338e8b8a64112723209db35ce301b`.

| Observation | 10 → 50 Hz | 50 → 10 Hz |
|---|---:|---:|
| Sent / MCU parser counter delta | 1,798 / 1,798 | 1,799 / 1,799 |
| Complete reports after warmup | 177 | 177 |
| ISR bracket max, idle → final (µs) | 5.234 → 5.953 | 5.234 → 5.625 |
| Foreground max, idle → final (µs) | 51.296 → 52.703 | 50.500 → 52.390 |
| Timer-to-estimator maximum (µs) | 93 | 93 |
| Host parser events before / after warmup | 19 / 0 | 42 / 0 |

In both runs the ISR and foreground records increased in the first active phase, regardless of rate. These lifetime maxima cannot rank the two rates. Both runs had a queue peak of one and no reported late completions, overruns or peripheral errors after warmup. In the reverse run all 42 host parser events occurred within 49 ms of recorder start, including one CRC error. Old board timestamps (1,303,000 ms) preceded fresh ones (5,500 ms). This is consistent with buffered startup traffic, not proof of the CRC error's cause.

Retain the superloop for this workload. For wire timing use a separate SPI capture; neither simulator timestamps nor host receive times measure chip-select width.
