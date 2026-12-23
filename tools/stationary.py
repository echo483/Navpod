"""Summarize a single uninterrupted NavPod V3.2 bench recording, not flight accuracy."""

import argparse
import hashlib
import math
from collections import defaultdict
from itertools import pairwise
from pathlib import Path
from statistics import fmean, linear_regression, median, stdev

from mav_monitor import Monitor, mav


def window(raw, prefix=b""):
    """Carry a partial frame across adjacent reads. Never skip damage inside raw."""
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    prior = parser.parse_buffer(prefix) or []
    print("Prior parser events:", sum(isinstance(m, mav.MAVLink_bad_data) for m in prior))
    for m in prior:
        if isinstance(m, mav.MAVLink_statustext_message):
            print(f"[STM32 prior] {m.text}")
    carry = parser.buf_len()
    frames = parser.parse_buffer(raw) or []
    tail = parser.buf_len()
    if not frames or any(isinstance(m, mav.MAVLink_bad_data) for m in frames):
        raise ValueError("empty or corrupt window; check the original bytes with mav_monitor.py")
    if any((m.get_srcSystem(), m.get_srcComponent()) != (1, 191) for m in frames):
        raise ValueError("unexpected MAVLink source")
    if any((b.get_seq() - a.get_seq()) % 256 != 1 for a, b in pairwise(frames)):
        raise ValueError("sequence discontinuity")
    data = (prefix + raw)[len(prefix) - carry:len(prefix) + len(raw) - tail]
    if data != b"".join(m.get_msgbuf() for m in frames):
        raise ValueError("non-contiguous frame bytes")
    print(f"{len(frames)} frames; {carry} bytes carried, {tail} incomplete bytes at end")
    return frames, data


GYRO_KEYS = ("gc_bx", "gc_by", "gc_bz", "gc_check", "gc_rz", "gc_oldz",
             "gc_peakz", "gc_ready", "gc_skip", "gc_retry")
BOOT_KEYS_V34 = (*GYRO_KEYS, "rst_cause")


def describe_reset_cause(mask_val):
    if not math.isfinite(mask_val) or mask_val < 0 or mask_val != int(mask_val):
        return "INVALID"
    mask = int(mask_val)
    bits = ((0x10, "IWDG1"), (0x20, "WWDG1"), (0x08, "SFT"), (0x04, "POR"),
            (0x01, "BOR"), (0x02, "PIN"), (0x40, "LPWR"))
    names = [name for bit, name in bits if mask & bit]
    return "|".join(names) if names else "NONE"


def describe(name, seconds, values):
    if len(values) < 2 or not all(map(math.isfinite, values)):
        raise ValueError(f"{name}: missing or invalid observations")
    slope, intercept = linear_regression(seconds, values)
    residual = [v - intercept - slope * t for t, v in zip(seconds, values, strict=True)]
    print(f"{name:18} {len(values):6} {fmean(values):13.6f} {stdev(values):10.6f} "
          f"{min(values):13.6f} {max(values):13.6f} {60*slope:11.6f} {stdev(residual):10.6f}")


def summarize(frames):
    streams, metrics, reports = defaultdict(list), defaultdict(list), defaultdict(set)
    gyro_at = {}
    attitude = []
    monitor = Monitor()
    for m in frames:
        if isinstance(m, mav.MAVLink_statustext_message):
            print(f"[STM32] {m.text}")
        elif isinstance(m, mav.MAVLink_highres_imu_message):
            monitor.sensor(m)
            streams[m.fields_updated].append(m)
        elif isinstance(m, mav.MAVLink_named_value_float_message):
            key = m.name.rstrip("\x00")
            if key in reports[m.time_boot_ms]:
                raise ValueError(f"{key}: duplicate diagnostic in snapshot {m.time_boot_ms}")
            metrics[key].append((m.time_boot_ms, m.value))
            reports[m.time_boot_ms].add(key)
            if key in BOOT_KEYS_V34:
                if m.time_boot_ms in gyro_at:
                    raise ValueError(f"multiple gyro diagnostics in snapshot {m.time_boot_ms}")
                gyro_at[m.time_boot_ms] = key
            monitor.metrics[key] = m.value
            monitor.end_us = max(monitor.end_us, 1000*m.time_boot_ms)
        elif isinstance(m, mav.MAVLink_attitude_message):
            attitude.append(m)
            monitor.end_us = max(monitor.end_us, 1000*m.time_boot_ms)
    has_v34 = "rst_cause" in metrics or "wdg_kicks" in metrics
    rot_keys = BOOT_KEYS_V34 if has_v34 else GYRO_KEYS
    fixed_expected = 36 if has_v34 else 35
    timing = {"ue_first", "ue_last"}
    if timing.intersection(metrics):
        if not has_v34 or not timing.issubset(metrics):
            raise ValueError("incomplete UART fault timing")
        fixed_expected += len(timing)
    profile = {"rx_hwm", "rx_max_us", "rx_n", "rx_cpb", "rx_budget", "rx_resync"}
    if profile.intersection(metrics):
        if not (profile | timing).issubset(metrics):
            raise ValueError("incomplete RX profile")
        fixed_expected += len(profile)
    gyro = {key: metrics.pop(key) for key in rot_keys if key in metrics}
    if monitor.invalid or len(metrics) != fixed_expected or len(reports) < 3:
        raise ValueError("invalid samples or incomplete V3.x telemetry")
    expected = fixed_expected + bool(gyro)
    interior = list(reports.items())[1:-1]
    if any(len(row) != expected for _, row in interior):
        raise ValueError("incomplete interior snapshot")
    if gyro:
        if (len(gyro) != len(rot_keys) or
                any(ts not in gyro_at for ts, _ in interior) or
                any(len({v for _, v in points}) != 1 or not math.isfinite(points[0][1])
                    for points in gyro.values())):
            raise ValueError("incomplete or changing V3.3 calibration diagnostics")
        gyro_seq = sorted(gyro_at.items())
        if any(t1 - t0 != 500 or (rot_keys.index(k1) - rot_keys.index(k0)) % len(rot_keys) != 1
               for (t0, k0), (t1, k1) in pairwise(gyro_seq)):
            raise ValueError("out-of-order or non-contiguous V3.3 calibration rotation")
    for key, points in metrics.items():
        if not all(math.isfinite(value) for _, value in points):
            raise ValueError(f"{key}: nonfinite steady-state metric")
        if any(b[0] - a[0] != 500 for a, b in pairwise(points)):
            raise ValueError(f"{key}: expected continuous 500 ms snapshots")
    if gyro:
        values = {key: points[0][1] for key, points in gyro.items()}
        extra = f" rst_cause={describe_reset_cause(values['rst_cause'])}" if "rst_cause" in values else ""
        print("Accepted boot calibration (FRD deg/s): " + " ".join(
            f"{key}={values[key]:.6g}" for key in GYRO_KEYS) + extra)
    print("Channel                 n          mean         SD           min           max   trend/min   resid SD")
    for name, mask in (("IMU", 63), ("mag", 448), ("baro", 4608)):
        samples = streams[mask]
        if len(samples) < 2:
            raise ValueError(f"{name}: insufficient samples")
        stamps = [m.time_usec for m in samples]
        gaps = sorted(b - a for a, b in pairwise(stamps))
        p99 = gaps[math.ceil(0.99 * len(gaps)) - 1]
        print(f"{name}: {1e6/fmean(gaps):.4f} Hz; gap median/p99/max (us): {median(gaps)}/{p99}/{gaps[-1]}")
        times = [t / 1e6 for t in stamps]
        if mask == 4608:
            describe("pressure Pa", times, [100*m.abs_pressure for m in samples])
            describe("temperature C", times, [m.temperature for m in samples])
            continue
        groups = [("acc", "m/s2", 1), ("gyro", "rad/s", 1)] if mask == 63 else [("mag", "uT", 100)]
        for group, unit, scale in groups:
            axes = [[scale * getattr(m, axis + group) for m in samples] for axis in "xyz"]
            for axis, values in zip("xyz", axes, strict=True):
                describe(f"{group} {axis} {unit}", times, values)
            describe(f"{group} norm {unit}", times, [math.hypot(*v) for v in zip(*axes, strict=True)])
    describe("height m", [t/1000 for t, _ in metrics["rel_alt_m"]], [v for _, v in metrics["rel_alt_m"]])
    if len(attitude) < 2 or any(b.time_boot_ms <= a.time_boot_ms for a, b in pairwise(attitude)):
        raise ValueError("missing or nonmonotonic attitude")
    times = [m.time_boot_ms / 1000 for m in attitude]
    for axis in ("roll", "pitch", "yaw"):
        angles = [getattr(m, axis) for m in attitude]
        # Unwrap before fitting. Yaw is gyro integration, not a heading reference.
        unwrapped = [math.degrees(angles[0])]
        for a, b in pairwise(angles):
            unwrapped.append(unwrapped[-1] + math.degrees(math.remainder(b - a, math.tau)))
        describe(f"{axis} deg", times, unwrapped)
    for key, points in sorted(metrics.items()):
        vals = [v for _, v in points]
        print(f"{key:10} n={len(vals)} ms={points[0][0]}..{points[-1][0]} "
              f"first/last={vals[0]:.7g}/{vals[-1]:.7g} range={min(vals):.7g}..{max(vals):.7g}")
    issues = monitor.sensor_issues(require_health=True)
    # The live screen checks the last values. Check history too: a file with
    # a stale interval or reset must not pass just because it ends healthy.
    for key in ("sens_state", "bmp_boot", "i2c_last", "uart_flags", "uart_err"):
        if len({value for _, value in metrics[key]}) != 1:
            issues.append(f"{key}: changed or missing")
    for key in ("bmp_n", "mag_n"):
        if len(metrics[key]) < 2 or any(b[1] <= a[1] for a, b in pairwise(metrics[key])):
            issues.append(f"{key}: no progress")
    if "wdg_kicks" in metrics and (len(metrics["wdg_kicks"]) < 2 or any(b[1] <= a[1] for a, b in pairwise(metrics["wdg_kicks"]))):
        issues.append("wdg_kicks: no progress")
    return issues


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("raw", type=Path, help="one steady window, starting on a frame or with --prior")
    ap.add_argument("--prior", type=Path, help="immediately preceding bytes from the SAME open port")
    ap.add_argument("--aligned", type=Path, help="save contiguous complete frames for strict replay")
    args = ap.parse_args()
    raw = args.raw.read_bytes()
    print("SHA-256", hashlib.sha256(raw).hexdigest())
    frames, data = window(raw, args.prior.read_bytes() if args.prior else b"")
    if args.aligned:
        with args.aligned.open("xb") as out:
            out.write(data)
    issues = summarize(frames)
    print("Sensor screen:", ", ".join(issues) if issues else "pass")
    return int(bool(issues))


if __name__ == "__main__":
    raise SystemExit(main())
