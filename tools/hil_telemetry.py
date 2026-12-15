"""Bench only: local SITL ATTITUDE -> MCU. No MCU commands forwarded to SITL."""

import argparse
import json
import time
from pathlib import Path

import serial
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--reverse", action="store_true", help="Run 50 Hz before 10 Hz")
    args = ap.parse_args()
    loads = [("low", 10, 30), ("high", 50, 30)]
    if args.reverse:
        loads.reverse()
    with args.output.open("x") as out:
        start = time.monotonic()

        def log(event, **data):
            print(
                json.dumps(
                    dict(s=round(time.monotonic() - start, 6), event=event, **data)
                ),
                file=out,
            )

        link = mavutil.mavlink_connection(
            "tcp:127.0.0.1:5760", source_system=255, source_component=190
        )
        try:
            hb = link.wait_heartbeat(timeout=20)
            if not hb or (hb.get_srcSystem(), hb.get_srcComponent()) != (1, 1):
                raise RuntimeError("Expected SITL heartbeat from 1:1")
            log("heartbeat", system=1, component=1)
            with serial.Serial(
                args.port, 115200, timeout=0.005, write_timeout=0.2, exclusive=True
            ) as uart:
                rx = mav.MAVLink(None)
                rx.robust_parsing = True
                tx = mav.MAVLink(uart, srcSystem=1, srcComponent=1)
                for phase, hz, duration in [
                    ("idle", 0, 15),
                    *loads,
                    ("cooldown", 0, 15),
                ]:
                    print(phase, hz, "Hz", duration, "s", flush=True)
                    log("phase", name=phase, hz=hz, duration=duration)
                    # Request only simulated attitude. Zero restores the default stream rate.
                    link.mav.command_long_send(
                        1,
                        1,
                        mav.MAV_CMD_SET_MESSAGE_INTERVAL,
                        0,
                        mav.MAVLINK_MSG_ID_ATTITUDE,
                        1000000 // hz if hz else 0,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                    end = time.monotonic() + duration
                    sent = 0
                    while time.monotonic() < end:
                        for _ in range(64):
                            msg = link.recv_match(blocking=False)
                            if msg is None:
                                break
                            if msg.get_type() == "COMMAND_ACK":
                                log("ack", command=msg.command, result=msg.result)
                            if (
                                hz
                                and msg.get_type() == "ATTITUDE"
                                and (msg.get_srcSystem(), msg.get_srcComponent())
                                == (1, 1)
                            ):
                                tx.attitude_send(
                                    msg.time_boot_ms,
                                    msg.roll,
                                    msg.pitch,
                                    msg.yaw,
                                    msg.rollspeed,
                                    msg.pitchspeed,
                                    msg.yawspeed,
                                )
                                sent += 1
                                log("tx", sim_ms=msg.time_boot_ms)
                        for m in rx.parse_buffer(uart.read(uart.in_waiting or 1)) or []:
                            kind = m.get_type()
                            if isinstance(m, mav.MAVLink_named_value_float_message):
                                log(
                                    "metric",
                                    ms=m.time_boot_ms,
                                    key=m.name.rstrip("\0"),
                                    value=m.value,
                                )
                            elif isinstance(m, mav.MAVLink_bad_data):
                                log("bad", reason=m.reason)
                            else:
                                log(
                                    "rx",
                                    kind=kind,
                                    seq=m.get_seq(),
                                    ms=getattr(m, "time_boot_ms", None),
                                )
                    log("phase_end", name=phase, sent=sent)
                    out.flush()
                    if hz and not sent:
                        raise RuntimeError("No live SITL attitude received")
                log("end")
        finally:
            link.close()


if __name__ == "__main__":
    main()
