# 17 · Measuring the RX queue, drain budget and frame copy on STM32H753

**Decision: keep the 255-byte `Frame::payload` and 64-byte drain budget.** Shrinking the accepted-frame copy from 264 to 76 bytes saved 368 bytes of `navpod_main` static stack frame but changed weighted RX processing cost by only ~0.85% on the target (84.81 → 84.09 cycles/byte). Under the 99,698-byte corrupt-wire replay (~98.8% peak offered line rate), the 511-byte SPSC RX ring never exceeded 15 bytes (~2.9% full) and `rx_budget` stayed zero.

The host-side benchmark in [16](16_silicon.md) saw ~8.5% faster desktop execution on the same flood stream; the Cortex-M7 DWT measurement showed almost no speed gain because UART bytes arrive one by one across loop iterations and non-parser foreground overhead dominates.

## Setup and controls

- **Physical:** NUCLEO-H753ZI (`STM32H753ZIT6` @ 64 MHz HSI), USART3 @ 115200 8N1 over ST-Link VCP, stationary ISM330DHCX / BMP388 / LIS3MDL.
- **Simulated input:** exact 372-write, 99,698-byte host-to-MCU stream from [14_flood.jsonl.gz](14_flood.jsonl.gz) (SHA-256 `9eb0af43cd541bb5e7dfad881705ab73631d63af79867f732f38328e3eb0dde7`, 2,282 intended valid frames, 90 corrupt bursts with CRC, incompatibility, and truncated-frame faults). Replayed twice per build on a single continuously open VCP handle (`4 s` attach + two `33 s` windows). Recorded ACKs, **not** a closed-loop ArduPilot flight test.
- **Control (`wide`, `V3.6`, commit `b40385f`):** local BIN SHA-256 `49d5a6cb502710619b41f24a160ae63fcafc5757c4713f4432ee21f528fad34e`. Flashed, baselined stationary (`12 s`, strict screen pass), replayed twice ([17_wide.jsonl.gz](17_wide.jsonl.gz)).
- **Variant (`compact`, `V3.6B`, [17_compact.patch](17_compact.patch)):** local BIN SHA-256 `8e7d6e9c632b92a120affc301902452af11c48b57b71ba3296237142ae5947e3`. Flashed, baselined stationary (`12 s`, strict screen pass), replayed twice ([17_compact.jsonl.gz](17_compact.jsonl.gz)).
- **Restoration:** control BIN re-flashed and verified via OpenOCD (`Verified OK`) plus stationary capture (`NAVPOD: CAL DONE - TIM2 200Hz SENSOR V3.6`, `Sensor screen: pass`, `uart_err=0`). OpenOCD logged its known `0x5c001004` DBGMCU read error during connect under reset before programming and verifying cleanly.

## Target measurements

| Metric (per 99,698 B replay) | Control `wide` (trial 1 / 2) | Variant `compact` (trial 1 / 2) |
|---|---:|---:|
| Bytes drained (`sum(rx_n)`) | 99,698 / 99,698 | 99,698 / 99,698 |
| Valid frames accepted (`rx_frames`) | 2,282 / 2,282 | 2,282 / 2,282 |
| CRC-valid resyncs (`rx_resync`) | 90 / 90 | 90 / 90 |
| 64-byte drain budget hits (`rx_budget`) | 0 / 0 | 0 / 0 |
| Peak RX ring occupancy (`rx_hwm`, cap 511 B) | 15 / 15 B | 15 / 15 B |
| Peak single drain (`rx_max_us`) | 64.58 / 55.64 µs | 54.69 / 62.97 µs |
| Weighted RX cost (`rx_cpb`) | 84.95 / 84.67 cyc/B | 84.14 / 84.04 cyc/B |
| Observed `tim_dr_us` max | 109 / 115 µs | 115 / 116 µs |
| Host write-return lag max | 45.56 / 51.21 ms | 46.44 / 52.07 ms |
| Command retries (`confirmation > 0`) | 1 / 0 | 0 / 0 |

All steady-window integrity counters remained zero across all four trials (`rx_ovr`, `tx_ovr`, `ring_ovr`, `dr_late`, `spi_err`, `dma_err`, `sens_err`, `sens_skip`, `uart_err`, `uart_flags`). Every interior report carried all 45 keys at 2 Hz with advancing watchdog kicks. The single command retry in control trial 1 occurred when the 2 Hz report retry timer fired before the recorded ACK arrived (host write lag, not a dropped command).

| ARM `-O2` build footprint | Control `wide` | Variant `compact` | Delta |
|---|---:|---:|---:|
| `.text` | 38,372 B | 38,380 B | +8 B |
| `.data` / `.bss` | 84 / 4,584 B | 84 / 4,584 B | 0 B |
| `navpod_main` static stack frame | 2,728 B | 2,360 B | -368 B |
| `Parser::recover_suffix` static frame | 40 B | 48 B | +8 B |

Static stack frames are compiler-reported (`-fstack-usage`), not measured runtime stack peaks. `rx_cpb` and `rx_max_us` bracket the foreground drain with DWT cycles, so they include interrupt preemption and MAVLink dispatch, not pure parser instructions.

## Why the SPSC ring and 64-byte budget stay as-is

- `SpscRingBuffer::push_depth` reuses the `tail_` load already needed for the full check (`(next - t) & kMask`). Disassembly of `USART3_IRQHandler` confirms the same acquire/release barriers and bitfield wraps with no extra atomic read.
- At 115200 8N1 (~86.8 µs/byte), the foreground loop wakes on every 5 ms IMU tick (and immediately on UART IRQ exit from `WFI`) and drains at ~1.3 µs/byte. Peaking at 15/511 bytes (~2.9%) means neither RX DMA nor a larger ring is justified at this baud rate.
- `rx_budget == 0` across 398,792 replayed bytes shows the 64-byte foreground cap never throttled legitimate traffic while still bounding worst-case foreground stall if a higher-baud or bus-error storm ever filled the ring.
- Keeping `kMaxPayloadBytes` preserves MAVLink v2 schema compatibility (including larger messages if we later ingest `ODOMETRY` or `GPS_INPUT`) without paying a meaningful cycle penalty. If DTCM stack pressure ever becomes tight, [17_compact.patch](17_compact.patch) is already proven and saves 368 bytes cleanly.

## Offline reproduction

```sh
# Full offline verification gate (Debug ASan/UBSan + Release + ARM build & layout audit)
bash tools/verify.sh

# Inspect both hardware A/B recordings directly
.venv/bin/python tools/rx_profile.py docs/bringup/17_wide.jsonl.gz
.venv/bin/python tools/rx_profile.py docs/bringup/17_compact.jsonl.gz
```
