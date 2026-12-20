"""Monitor NavPod MAVLink v2 or replay a byte-exact serial capture."""

import argparse
import math
import sys
import time
from contextlib import ExitStack

import serial
from pymavlink.dialects.v20 import ardupilotmega as mav


class Monitor:
    def __init__(self):
        self.parser = mav.MAVLink(None)
        self.parser.robust_parsing = True
        self.frames = self.bad = self.startup_bad = self.gaps = 0
        self.seq = None
        self.metrics = {}
        self.counts = {"imu": 0, "mag": 0, "baro": 0}
        self.latest = {}
        self.last_print = 0.0
        self.first_us = {}
        self.max_gap_us = dict.fromkeys(self.counts, 0)
        self.invalid = 0
        self.first_metrics = {}
        self.end_us = 0

    def feed(self, chunk):
        for msg in self.parser.parse_buffer(chunk) or ():
            if isinstance(msg, mav.MAVLink_bad_data):
                self.bad += 1
                if not self.frames:
                    self.startup_bad += 1
                if self.bad <= 3 or self.bad == self.startup_bad + 1:
                    print(f"BAD_DATA after {self.frames} frames: {msg.reason}; "
                          f"prefix={bytes(msg.data[:16]).hex()}", file=sys.stderr)
                continue
            if (msg.get_srcSystem(), msg.get_srcComponent()) != (1, 191):
                continue
            if self.seq is not None and msg.get_seq() != (self.seq + 1) % 256:
                self.gaps += 1
            self.seq = msg.get_seq()
            self.frames += 1
            if isinstance(msg, mav.MAVLink_statustext_message):
                print(f"[STM32] {msg.text}")
            elif isinstance(msg, mav.MAVLink_named_value_float_message):
                key = msg.name.rstrip("\x00")
                self.first_metrics.setdefault(key, msg.value)
                self.metrics[key] = msg.value
                self.end_us = max(self.end_us, 1000 * msg.time_boot_ms)
            elif isinstance(msg, mav.MAVLink_highres_imu_message):
                self.sensor(msg)
            elif isinstance(msg, mav.MAVLink_attitude_message):
                self.end_us = max(self.end_us, 1000 * msg.time_boot_ms)
                if time.monotonic() - self.last_print < 0.5:
                    continue
                self.last_print = time.monotonic()
                metrics = " ".join(f"{k}={v:.2f}" for k, v in sorted(self.metrics.items()))
                print(f"t={msg.time_boot_ms}ms roll={math.degrees(msg.roll):+.2f} "
                      f"pitch={math.degrees(msg.pitch):+.2f} yaw={math.degrees(msg.yaw):+.2f} "
                      f"bad={self.bad} gaps={self.gaps} {metrics}")
                for name, (stamp, values) in self.latest.items():
                    print(f"  {name}@{stamp}us: {values}")

    def sensor(self, msg):
        # NavPod sends one complete field group per packet. Never reuse other fields.
        if msg.fields_updated == 0x003F:
            name = "imu"
            values = (msg.xacc, msg.yacc, msg.zacc, msg.xgyro, msg.ygyro, msg.zgyro)
            text = (f"a_mps2={msg.xacc:.3f},{msg.yacc:.3f},{msg.zacc:.3f} "
                    f"g_radps={msg.xgyro:.4f},{msg.ygyro:.4f},{msg.zgyro:.4f}")
        elif msg.fields_updated == 0x01C0:
            name = "mag"
            values = (msg.xmag, msg.ymag, msg.zmag)
            text = f"chip_uT={100*msg.xmag:.2f},{100*msg.ymag:.2f},{100*msg.zmag:.2f}"
        elif msg.fields_updated == 0x1200:
            name = "baro"
            values = (msg.abs_pressure, msg.temperature)
            text = f"Pa={100*msg.abs_pressure:.2f} C={msg.temperature:.2f}"
        else:
            self.invalid += 1
            return
        stamp = msg.time_usec
        if not all(map(math.isfinite, values)) or (name in self.latest and stamp <= self.latest[name][0]):
            self.invalid += 1
            return
        self.first_us.setdefault(name, stamp)
        if name in self.latest:
            gap = stamp - self.latest[name][0]
            self.max_gap_us[name] = max(self.max_gap_us[name], gap)
        self.counts[name] += 1
        self.latest[name] = stamp, text
        self.end_us = max(self.end_us, stamp)

    def rates(self):
        return {name: round((count - 1) * 1e6 / (self.latest[name][0] - self.first_us[name]), 2)
                for name, count in self.counts.items() if count > 1}

    def sensor_issues(self, *, require_health=False):
        # A bench screen, not a calibration certificate or a WCET bound.
        issues = []
        for key in ("bmp_init", "mag_init", "sens_err", "sens_skip", "dr_late", "spi_err",
                    "dma_err", "tx_ovr", "rx_ovr", "ring_ovr"):
            if self.metrics.get(key) != 0:
                issues.append(key)
        if self.metrics.get("bus_clear") != 1:
            issues.append("bus_clear")
        if not math.isfinite(self.metrics.get("rel_alt_m", math.nan)):
            issues.append("rel_alt_m")
        if self.metrics.get("uart_err") != 0:
            issues.append("uart_err")
        if self.metrics.get("i2c_last", 0) != 0:  # absent on V3 and D1
            issues.append("i2c_last")
        if "gc_check" in self.metrics and not (
                math.isfinite(self.metrics["gc_check"]) and 0 <= self.metrics["gc_check"] <= 0.04):
            issues.append("gc_check")
        if require_health or "sens_state" in self.metrics or "bmp_boot" in self.metrics:
            if self.metrics.get("sens_state") != 0x111:
                issues.append("sens_state")
            boot = self.metrics.get("bmp_boot", math.nan)
            if not valid_word(boot) or int(boot) >> 16 == 0xFF or int(boot) & 0x33FF != 0x3300:
                issues.append("bmp_boot")
        rates = self.rates()
        for name, target in (("imu", 20), ("baro", 25), ("mag", 40)):
            if name not in rates or self.latest[name][0] - self.first_us[name] < 5_000_000:
                issues.append(f"{name}: insufficient samples")
            elif abs(rates[name] - target) > target * 0.1:
                issues.append(f"{name}: rate")
            elif max(self.max_gap_us[name], self.end_us - self.latest[name][0]) > 200_000:
                issues.append(f"{name}: stale")
        return issues


def valid_word(value: float) -> bool:
    return math.isfinite(value) and 0 <= value <= 0xFFFFFF and value == int(value)


def describe_health(value: float) -> str:
    if not valid_word(value) or int(value) & ~0x777:
        return "invalid diagnostic"
    labels = ("starting", "healthy", "stale", "failed")
    result = []
    for shift, name in ((0, "imu"), (4, "baro"), (8, "mag")):
        code = int(value) >> shift
        suffix = "+gap" if code & 4 else ""
        result.append(f"{name}={labels[code & 3]}{suffix}")
    return " ".join(result)


def describe_i2c(value: float) -> str:
    if not math.isfinite(value) or not 0 < value <= 0xFFFFFF or value != int(value):
        return "invalid diagnostic"
    code = int(value)
    op = "read" if code & 0x800000 else "write"
    addr, reg, status = (code >> 16) & 0x7F, (code >> 8) & 0xFF, code & 0xFF
    reason = {1: "Timeout", 2: "NACK", 3: "BadDeviceId", 4: "InvalidArg"}.get(status, str(status))
    return f"{op} addr=0x{addr:02X} subaddr=0x{reg:02X}: {reason}"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=float, default=0.0, help="seconds, zero runs indefinitely")
    ap.add_argument("--check-sensors", action="store_true", help="require healthy V3 sensor streams")
    ap.add_argument("--require-health", action="store_true", help="check sensors and require V3.2 diagnostics")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--capture", help="save original bytes to a new file")
    mode.add_argument("--replay", help="read raw bytes instead of a serial port")
    args = ap.parse_args()
    monitor = Monitor()
    with ExitStack() as stack:
        dest = stack.enter_context(open(args.capture, "xb")) if args.capture else None
        if args.replay:
            source = stack.enter_context(open(args.replay, "rb"))
        else:
            source = stack.enter_context(serial.Serial(args.port, args.baud, timeout=0.1))
        start = time.monotonic()
        try:
            while not args.duration or time.monotonic() - start < args.duration:
                chunk = source.read(128)
                if not chunk and args.replay:
                    break
                if dest:
                    dest.write(chunk)
                monitor.feed(chunk)
        except KeyboardInterrupt:
            pass
    issues = []
    if args.check_sensors or args.require_health:
        issues = monitor.sensor_issues(require_health=args.require_health)
    if "sens_state" in monitor.metrics:
        print("Acquisition:", describe_health(monitor.metrics["sens_state"]))
    boot = monitor.metrics.get("bmp_boot", math.nan)
    if valid_word(boot):
        word = int(boot)
        print(f"BMP388 PWR_CTRL=0x{word >> 16:02X}->0x{word >> 8 & 255:02X} "
              f"ERR_REG=0x{word & 255:02X} (FF=unread)")
    if fault := monitor.metrics.get("i2c_last"):
        print("Last failed I2C request:", describe_i2c(fault), file=sys.stderr)
    if issues:
        print("Sensor checks failed:", ", ".join(issues), file=sys.stderr)
    print(f"rates_hz={monitor.rates()} max_gap_us={monitor.max_gap_us} "
          f"uart_err_first={monitor.first_metrics.get('uart_err')} trailing_bytes={monitor.parser.buf_len()} "
          f"invalid_samples={monitor.invalid}")
    print(f"Summary: frames={monitor.frames}, bad_data={monitor.bad}, "
          f"before_first_frame={monitor.startup_bad}, seq_gaps={monitor.gaps}, "
          f"samples={monitor.counts}, metrics={monitor.metrics}")
    return int(bool(not monitor.frames or monitor.bad or monitor.gaps or monitor.invalid or issues))


if __name__ == "__main__":
    sys.exit(main())
