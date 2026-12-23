"""Cross-check actual C++ frames with the installed ArduPilot dialect."""
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from mav_monitor import Monitor, describe_health, describe_i2c, mav
from stationary import BOOT_KEYS_V34, GYRO_KEYS, summarize, window


def check(exe):
    assert describe_i2c(0x9C2702) == "read addr=0x1C subaddr=0x27: NACK"
    assert describe_i2c(0x771B01) == "write addr=0x77 subaddr=0x1B: Timeout"
    assert describe_i2c(math.nan) == "invalid diagnostic"
    data = subprocess.check_output([exe, "--emit"])
    imu, mag, baro = mav.MAVLink(None).parse_buffer(data)
    assert [m.time_usec for m in (imu, mag, baro)] == [5000, 15001, 25002]
    assert (imu.xacc, imu.yacc, imu.zacc, imu.xgyro, imu.ygyro, imu.zgyro) == (1, 2, -9, 4, 5, 6)
    assert (mag.xmag, mag.ymag, mag.zmag) == (-0.25, 0.5, 0.75)
    assert (baro.abs_pressure, baro.temperature) == (1013.25, -3.5)
    assert all(math.isnan(v) for v in (imu.xmag, mag.xacc, baro.pressure_alt))
    for size in (1, 7, 64, 128, len(data)):
        monitor = Monitor()
        for i in range(0, len(data), size):
            monitor.feed(data[i:i+size])
        assert monitor.frames == 3 and monitor.bad == monitor.gaps == 0
        assert monitor.counts == {"imu": 1, "baro": 1, "mag": 1}
        assert monitor.latest["baro"] == (25002, "Pa=101325.00 C=-3.50")
        assert monitor.latest["mag"] == (15001, "chip_uT=-25.00,50.00,75.00")
    # Split inside a frame, including the sequence wrap. Preserve the original
    # bytes, not a reconstruction that could silently skip a damaged frame.
    split = len(imu.get_msgbuf()) + 7
    frames, aligned = window(data[split:] + data[:6], data[:split])
    assert len(frames) == 2 and aligned == data[len(imu.get_msgbuf()):]
    # Synthetic timestamps exercise the bench screen; these are not bench data.
    monitor = Monitor()
    assert monitor.sensor_issues()
    for msg, step in ((imu, 50000), (baro, 40000), (mag, 25000)):
        for stamp in range(0, 6000001, step):
            msg.time_usec = stamp
            monitor.sensor(msg)
    monitor.metrics = dict.fromkeys(("bmp_init", "mag_init", "sens_err", "sens_skip", "dr_late",
                                     "spi_err", "dma_err", "tx_ovr", "rx_ovr", "ring_ovr",
                                     "uart_err", "rel_alt_m"), 0)
    monitor.metrics["bus_clear"] = 1
    assert not monitor.sensor_issues()
    assert "sens_state" in monitor.sensor_issues(require_health=True)
    monitor.metrics.update(sens_state=0x111, bmp_boot=0x003300)
    assert not monitor.sensor_issues(require_health=True)
    monitor.metrics["bmp_boot"] = 0x333300
    assert not monitor.sensor_issues(require_health=True)
    monitor.feed(subprocess.check_output([exe, "--health"]))
    assert describe_health(monitor.metrics["sens_state"]) == "imu=healthy baro=stale+gap mag=healthy"
    assert monitor.sensor_issues() == ["sens_state"]
    monitor.metrics["sens_state"] = 0x151  # recovered, missed a deadline
    assert monitor.sensor_issues() == ["sens_state"]
    monitor.metrics["sens_state"] = 0x111
    for value, ok in ((0, True), (0.04, True), (0.040001, False), (-0.000001, False), (math.nan, False)):
        monitor.metrics["gc_check"] = value
        assert ("gc_check" in monitor.sensor_issues()) is not ok
    monitor.metrics.pop("gc_check")
    for bad in (0x330300, 0x333304, 0xFFFFFF, math.nan):
        monitor.metrics["bmp_boot"] = bad
        assert monitor.sensor_issues() == ["bmp_boot"]
    monitor.sensor(mag)
    assert monitor.invalid == 1
    monitor.end_us += 200001
    assert "mag: stale" in monitor.sensor_issues()
    # Start inside a frame, then flip one payload bit after sync. Neither
    # startup garbage nor CRC failures may disappear from the totals.
    monitor = Monitor()
    monitor.feed(data[len(imu.get_msgbuf())-2:])
    assert monitor.bad == monitor.startup_bad > 0 and monitor.frames == 2
    corrupt = bytearray(data)
    corrupt[len(imu.get_msgbuf()) + 20] ^= 1
    monitor = Monitor()
    monitor.feed(bytes(corrupt))
    assert monitor.bad == monitor.gaps == 1 and monitor.startup_bad == 0
    assert monitor.frames == 2 and not monitor.counts["mag"]
    for damaged in (bytes(corrupt), imu.get_msgbuf() + baro.get_msgbuf(), b""):
        try:
            window(bytes(damaged))
        except ValueError:
            continue
        raise AssertionError("incomplete or damaged window accepted")
    check_v33_rotation()
    assert summarize(_build_stationary_frames(gyro_keys=BOOT_KEYS_V34, include_wdg=True,
                                              uart_keys=("ue_first", "ue_last"))) == []


def _build_stationary_frames(*, gyro_keys=GYRO_KEYS, snapshots=12, dup_key=None, mutate_gyro=False,
                             include_wdg=False, stall_wdg=False, uart_keys=()):
    fixed_keys = (
        "sens_state", "bmp_boot", "spi_avg_us", "isr_avg_us", "isr_max_us",
        "dr_avg_us", "dr_p99_us", "dr_wcet_us", "enc_max_us", "tim_dr_us",
        "dr_late", "e2e_max_us", "ring_ovr", "ring_hwm", "rx_ovr", "tx_ovr",
        "uart_err", "spi_err", "dma_err", "ew_nis", "ew_state", "spoof_us",
        "rx_frames", "uart_flags", "sens_skip", "rel_alt_m", "mag_used",
        "bus_clear", "bmp_init", "mag_init", "bmp_n", "mag_n", "sens_err",
        "sens_max", "i2c_last",
    )
    if include_wdg:
        fixed_keys = (*fixed_keys, *uart_keys, "wdg_kicks")
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=191)
    raw = bytearray()

    def emit(msg):
        raw.extend(msg.pack(encoder))
        encoder.seq = (encoder.seq + 1) % 256

    if gyro_keys:
        banner = b"NAVPOD: CAL DONE - TIM2 200Hz SENSOR V3.4" if include_wdg else b"NAVPOD: CAL DONE - TIM2 200Hz SENSOR V3.3"
        emit(encoder.statustext_encode(6, banner))
    duration_us = snapshots * 500_000
    for us in range(0, duration_us + 1, 50_000):
        emit(encoder.highres_imu_encode(us, 0.0, 0.0, -9.81, 0.0, 0.0, 0.0,
                                        math.nan, math.nan, math.nan,
                                        math.nan, math.nan, math.nan, math.nan, 0x003F))
        emit(encoder.attitude_encode(us // 1000, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    for us in range(0, duration_us + 1, 40_000):
        emit(encoder.highres_imu_encode(us, math.nan, math.nan, math.nan,
                                        math.nan, math.nan, math.nan,
                                        math.nan, math.nan, math.nan,
                                        1013.25, math.nan, math.nan, 25.0, 0x1200))
    for us in range(0, duration_us + 1, 25_000):
        emit(encoder.highres_imu_encode(us, math.nan, math.nan, math.nan,
                                        math.nan, math.nan, math.nan,
                                        0.2, -0.3, 0.4,
                                        math.nan, math.nan, math.nan, math.nan, 0x01C0))
    for idx in range(snapshots):
        ms = (idx + 1) * 500
        if gyro_keys:
            gkey = gyro_keys[idx % len(gyro_keys)]
            gval = 0.01 if gkey == "gc_check" else (6.0 if gkey == "rst_cause" else 1.0)
            if mutate_gyro and idx >= len(gyro_keys):
                gval += 0.5
            emit(encoder.named_value_float_encode(ms, gkey.encode(), gval))
        for key in fixed_keys:
            val = 0.0
            if key == "sens_state":
                val = float(0x111)
            elif key == "bmp_boot":
                val = float(0x003300)
            elif key == "bus_clear":
                val = 1.0
            elif key in ("bmp_n", "mag_n"):
                val = float(idx + 1)
            elif key == "wdg_kicks":
                val = 5.0 if stall_wdg else float((idx + 1) * 5)
            emit(encoder.named_value_float_encode(ms, key.encode(), val))
            if dup_key == key and idx == 2:
                emit(encoder.named_value_float_encode(ms, key.encode(), val))
    frames, _ = window(bytes(raw))
    return frames


def check_v33_rotation():
    keys = ("ue_first", "ue_last", "rx_hwm", "rx_max_us", "rx_n", "rx_cpb", "rx_budget", "rx_resync")
    assert summarize(_build_stationary_frames(gyro_keys=BOOT_KEYS_V34, include_wdg=True, uart_keys=keys)) == []
    # Valid V3.4 (11-key rotation + wdg_kicks), V3.3 (10-key), and V3.2 (35-key) streams.
    assert summarize(_build_stationary_frames(gyro_keys=BOOT_KEYS_V34, snapshots=13, include_wdg=True)) == []
    assert "wdg_kicks: no progress" in summarize(
        _build_stationary_frames(gyro_keys=BOOT_KEYS_V34, snapshots=13, include_wdg=True, stall_wdg=True))
    assert summarize(_build_stationary_frames()) == []
    assert summarize(_build_stationary_frames(gyro_keys=())) == []
    # Missing key, out-of-order rotation, duplicate key, and changing diagnostic value must fail.
    bad_cases = (
        {"gyro_keys": BOOT_KEYS_V34, "include_wdg": True, "uart_keys": keys[:-1]},
        {"gyro_keys": BOOT_KEYS_V34, "include_wdg": True, "uart_keys": ("ue_first",)},
        {"gyro_keys": GYRO_KEYS[:-1]},
        {"gyro_keys": (GYRO_KEYS[1], GYRO_KEYS[0], *GYRO_KEYS[2:])},
        {"dup_key": "spi_err"},
        {"mutate_gyro": True},
        {"gyro_keys": GYRO_KEYS, "include_wdg": True},  # V3.4 missing rst_cause
    )
    for kwargs in bad_cases:
        try:
            summarize(_build_stationary_frames(**kwargs))
        except ValueError:
            continue
        raise AssertionError(f"bad V3.x telemetry accepted: {kwargs}")


if __name__ == "__main__":
    check(sys.argv[1])
