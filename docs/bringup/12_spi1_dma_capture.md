# 12 · SPI1 DMA logic-analyzer capture

Firmware `2c07ed1`, NUCLEO-H753ZI + ISM330DHCX, stationary. FX2-based 8-channel analyzer (fx2lafw driver), 24 MS/s, 1 s. [Raw capture](12_spi1_dma_24mhz.sr).

| Channel | Signal | STM32 pin | Header |
|---|---|---|---|
| D0 | SCK | PA5 | D13 |
| D1 | MOSI | PB5 | D11 |
| D2 | MISO | PA6 | D12 |
| D3 | CS# (active low) | PD14 | D10 |

Decode (SPI mode 3):

```sh
sigrok-cli -i docs/bringup/12_spi1_dma_24mhz.sr \
  -P spi:clk=D0:mosi=D1:miso=D2:cs=D3:cpol=1:cpha=1 -A spi=mosi-transfer | sort | uniq -c
```

Expected: 201 identical MOSI transfers `A2 00 …` — read bit plus register `0x22` (OUTX_L_G), then 12 data bytes.

| Measurement (from raw samples) | Result |
|---|---:|
| Complete transactions | 201, each 104 SCK rising edges inside CS# low |
| SCK edges outside CS# low | 0 |
| SCK frequency, mean | 2.0082 MHz |
| CS#-to-CS# period, mean (min–max) | 4979.54 µs (4978.00–4981.13) |
| CS# low time, mean (min–max) | 56.76 µs (56.67–58.38) |
| CS# fall to first SCK rising edge, mean | 3.56 µs |
| Last SCK rising edge to CS# rise, mean | 1.91 µs |

Resolution is one sample, 41.7 ns. That is enough for edge counts and microsecond intervals. It cannot verify the sensor's 5 ns setup or 15 ns hold limits; those need faster sampling or an oscilloscope.

SCK and the TIM2 period are both about 0.41% fast relative to the analyzer clock. One common reference offset would explain that; this capture cannot tell whether the MCU or analyzer clock is responsible.

Two bursts, 100 periods apart, held CS# low about 1.6 µs longer than typical. The 2 Hz telemetry report has the same spacing. That is a correlation, not a measured cause. A second 1 s capture (not committed) reproduced all counts and the same spacing.
