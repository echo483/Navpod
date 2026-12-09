#!/usr/bin/env python3
"""Host MAVLink v2 serial monitor for NavPod NUCLEO-H753ZI (/dev/ttyACM0 @ 115200)."""

import argparse
import math
import sys
import time
import serial
from pymavlink.dialects.v20 import ardupilotmega as mav


def main() -> int:
    ap = argparse.ArgumentParser(description="Decode live MAVLink v2 from NavPod STM32H753")
    ap.add_argument("--port", default="/dev/ttyACM0", help="Serial device (default: /dev/ttyACM0)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    ap.add_argument("--duration", type=float, default=0.0, help="Stop after N seconds (0 = forever)")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    parser = mav.MAVLink(None)
    parser.robust_parsing = True

    metrics: dict[str, float] = {}
    frames = 0
    bad_frames = 0
    last_print = 0.0
    t_start = time.monotonic()

    print(f"Listening on {args.port} @ {args.baud} baud (MAVLink v2)...")
    try:
        while True:
            if args.duration > 0.0 and (time.monotonic() - t_start) >= args.duration:
                break
            chunk = ser.read(128)
            if not chunk:
                continue
            for b in chunk:
                msg = parser.parse_char(bytes([b]))
                if msg is None:
                    continue
                mtype = msg.get_type()
                if mtype == "BAD_DATA":
                    bad_frames += 1
                    continue
                frames += 1
                if mtype == "STATUSTEXT":
                    print(f"[STM32] {msg.text}")
                elif mtype == "NAMED_VALUE_FLOAT":
                    metrics[msg.name.rstrip("\x00")] = msg.value
                elif mtype == "ATTITUDE":
                    now = time.monotonic()
                    if now - last_print >= 0.1:
                        last_print = now
                        r = math.degrees(msg.roll)
                        p = math.degrees(msg.pitch)
                        y = math.degrees(msg.yaw)
                        m_str = " ".join(f"{k}={v:.2f}" for k, v in sorted(metrics.items()))
                        print(
                            f"t={msg.time_boot_ms:7d}ms | roll={r:+6.2f} deg  pitch={p:+6.2f} deg  yaw={y:+7.2f} deg | "
                            f"frames={frames} bad={bad_frames} | {m_str}"
                        )
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print(f"\nSummary: frames={frames}, bad_data={bad_frames}, metrics={metrics}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
