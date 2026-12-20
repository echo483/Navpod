"""Cross-check actual C++ frames with the installed ArduPilot dialect."""
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from mav_monitor import Monitor, describe_health, describe_i2c, mav
from stationary import window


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


if __name__ == "__main__":
    check(sys.argv[1])