# TIM2 + SPI1 DMA — bare-metal bench comparison

NUCLEO-H753ZI / ISM330DHCX, 200 Hz. Reference: [08](08_spi1_dma_live.txt). Candidate: [09](09_tim2_live.txt), working tree based on `2711fa1`. Both captures include movement and report no incoming MAVLink frames. This tests acquisition and local processing, not loaded bidirectional HIL or attitude accuracy.

| Reported metric (µs) | 08 | 09 |
|---|---:|---:|
| SPI transfer bracket, mean | 57.121 | 57.065 |
| Timed TIM2 + DMA ISR regions, mean | 6.632 | 3.565 |
| Timed ISR regions, max | 8.484 | 5.234 |
| IMU estimator update, mean | 23.106 | 23.337 |
| IMU estimator update, max | 31.093 | 30.609 |
| Consumer processing, max (`e2e_max_us`) | 62.968 | 51.484 |
| TIM2 release to estimator completion, max | — | 93 |

The monitor printed board times 273.65–288.65 s in 08 and 24.80–84.90 s in 09. Firmware means and maxima accumulate since startup; printed rows repeat cached telemetry. These are not matched windows or independent samples. ISR timing excludes queue publication and exception overhead. The p99 field is a histogram upper bound, not an exact quantile. Maxima are observations, not guaranteed WCET.

09: 3,848 frames decoded by the host, zero bad data. No reported late completions, DMA/SPI errors or ring overruns. IMU high-water mark was one after publication; 08 sampled after pop, so do not compare the old zero. The 93 µs maximum was already present at the first reported value. It is 1.86% of the 5,000 µs period, not CPU utilization.

**Open observation:** `uart_err` was already 1 at board time 25.05 s and remained 1 through 84.90 s. It aggregates PE/FE/NE/ORE; neither cause nor event time is known. `bad_data` measures the other direction. The 08 firmware did not report `uart_err`.

**Reset check:** [10](10_tim2_reset_live.txt) contains two boots. All 26 host `BAD_DATA` events were counted before the new boot banner. The count stayed flat after reset. The monitor retains the previous metrics until each new report arrives: `uart_err` first displayed zero at 550 ms on the new clock and stayed zero. This does not establish the cause of the earlier error. The new run again reported a maximum of 93 µs, zero late completions and a queue peak of one.

**Decision:** retain the bounded superloop. Compare the same build under inbound HIL traffic. Check that `rx_frames` advances and track queue depth, latency and errors before changing scheduling.
