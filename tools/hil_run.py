"""Run from repo root. All flight commands go only to the disposable simulator."""

import argparse
import json
import math
import subprocess
import time
from pathlib import Path

import serial
from hil_sitl import STREAMS, digest, hover
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav
from serial.tools.list_ports import comports

CMD = mav.MAV_CMD_SET_EKF_SOURCE_SET
VEL = "SIM_GPS1_GLTV_X"
POS = "SIM_GPS1_GLTCH_X"
CASES = {"step": 6, "ramp": 10, "blackout": 8, "flood": 9}


def stimulus(case, t):
    if case == "ramp":
        return 0.25 * int(t * 5) / 5
    return 6.0


def body(flow, distance):
    # AP_OpticalFlow_SITL.cpp:89 and GCS_Common.cpp:2995. Near-level hover only.
    return flow.flow_comp_m_y * distance, -flow.flow_comp_m_x * distance


class Bridge:
    def __init__(self, link, port, log):
        self.link, self.port, self.log = link, port, log
        self.rx = mav.MAVLink(None)
        self.rx.robust_parsing = True
        self.tx = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        self.cache = {}
        self.last_gps = 0
        self.last_flow = 0
        self.pending = {}
        self.flood = 0
        self.blind = False
        self.feed = False

    def pack(self, m):
        frame = m.pack(self.tx)
        self.tx.seq = (self.tx.seq + 1) % 256
        return frame

    def send(self, data, count, kind):
        if self.port.write(data) != len(data):
            raise OSError("short serial write")
        self.log("tx", kind=kind, n=count, wire=data.hex())

    def pair(self):
        if not self.feed or not all(k in self.cache for k in STREAMS):
            return
        a, g, f, _, _, r = [self.cache[k] for k in STREAMS]
        if g.time_usec <= self.last_gps or f.time_usec <= self.last_flow:
            return
        self.last_gps, self.last_flow = g.time_usec, f.time_usec
        if g.fix_type < 3 or 65535 in (g.vel, g.cog) or not 0 <= r.distance < 20:
            raise ValueError("invalid observation")
        x, y = body(f, r.distance)
        q = 0 if self.blind or r.distance < 1 else f.quality
        of = self.tx.optical_flow_encode(
            f.time_usec * 1000, 0, 0, 0, x, y, q, r.distance
        )
        self.send(self.pack(a) + self.pack(of) + self.pack(g), 3, "pair")
        if self.flood:
            good = self.pack(a)
            # Bad CRC, unsupported incompatibility bit, then a truncated frame
            # immediately followed by a valid frame (no quiet padding).
            junk = (
                good[:-1]
                + bytes([good[-1] ^ 1])
                + good[:2]
                + b"\x80"
                + good[3:10]
                + good[:13]
            )
            self.send(
                junk + b"".join(self.pack(a) for _ in range(self.flood)),
                self.flood,
                "burst",
            )

    def pump(self):
        for _ in range(60):
            m = self.link.recv_match(blocking=False)
            if not m:
                break
            if (m.get_srcSystem(), m.get_srcComponent()) != (1, 1):
                continue
            k = m.get_type()
            if k in STREAMS or k in ("STATUSTEXT", "HEARTBEAT"):
                self.log("sim", **m.to_dict())
                self.cache[k] = m
                if k in ("GPS_RAW_INT", "OPTICAL_FLOW"):
                    self.pair()
            elif k == "PARAM_VALUE" and m.param_id in self.pending:
                v = self.pending.pop(m.param_id)
                self.log("echo", name=m.param_id, value=m.param_value)
                if not math.isclose(v, m.param_value, rel_tol=1e-5):
                    raise ValueError(m)
            elif k == "COMMAND_ACK" and m.command == CMD:
                self.log("ack", result=m.result)
                self.send(
                    self.pack(self.tx.command_ack_encode(CMD, m.result)), 1, "ack"
                )
        data = self.port.read(128)
        if not data:
            return
        self.log("rx", wire=data.hex())
        for m in self.rx.parse_buffer(data) or []:
            if m.get_type() != "COMMAND_LONG" or m.command != CMD:
                continue
            if (m.get_srcSystem(), m.get_srcComponent()) != (
                1,
                191,
            ) or m.param1 not in (1, 2):
                raise ValueError(m)
            self.log(
                "cmd",
                src=m.param1,
                confirmation=m.confirmation,
                ms=self.cache["LOCAL_POSITION_NED"].time_boot_ms,
            )
            print("MCU request", m.param1, m.confirmation)
            self.link.mav.command_long_send(
                1, 1, CMD, m.confirmation, m.param1, 0, 0, 0, 0, 0, 0
            )

    def set(self, name, value):
        if name in self.pending:
            raise TimeoutError(name)
        self.pending[name] = value
        self.log("set", name=name, value=value)
        self.link.mav.param_set_send(
            1, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32
        )

    def phase(self, name, duration):
        print(name, flush=True)
        self.log("phase", name=name)
        start = time.monotonic()
        self.feed = name not in ("idle", "drain")
        if name == "step":
            self.set(POS, 0.00001)
        if name == "recover":
            self.set(VEL, 0)
            self.set(POS, 0)
        last = None
        while (t := time.monotonic() - start) < duration:
            if name in CASES:
                v = stimulus(name, t)
                if last != v:
                    self.set(VEL, v)
                last = v
            self.blind = name == "blackout" and t < 3
            self.flood = (8, 16, 24)[min(2, int(t / 3))] if name == "flood" else 0
            self.pump()
        if self.pending:
            raise TimeoutError(self.pending)


def run(folder, case):
    folder.mkdir(parents=True, exist_ok=False)
    ports = [p for p in comports() if (p.vid, p.pid) == (0x0483, 0x374E)]
    if len(ports) != 1 or ports[0].device != "/dev/ttyACM0":
        raise RuntimeError("check ST-Link VCP")
    with (folder / "events.jsonl").open("x") as file:
        start = time.monotonic()

        def log(event, **kw):
            print(
                json.dumps(
                    dict(t=round(time.monotonic() - start, 6), event=event, **kw),
                    separators=(",", ":"),
                ),
                file=file,
            )

        log(
            "bench",
            checkout=subprocess.check_output(
                ["git", "rev-parse", "HEAD"], text=True
            ).strip(),
            code={
                p.name: digest(p)
                for p in (Path(__file__), Path(__file__).with_name("hil_sitl.py"))
            },
            case=case,
            baud=115200,
            port=ports[0].device,
        )
        with (
            hover(folder, log) as link,
            serial.Serial(
                ports[0].device,
                115200,
                exclusive=True,
                timeout=0.002,
                write_timeout=0.3,
            ) as port,
        ):
            b = Bridge(link, port, log)
            b.phase("idle", 2)
            b.phase("baseline", 7)
            b.phase(case, CASES[case])
            b.phase("recover", 12)
            b.phase("drain", 3)
        for path in sorted((folder / "logs").glob("*.BIN")):
            log("dataflash", file=path.name, sha256=digest(path))
            d = mavutil.mavlink_connection(str(path))
            while (m := d.recv_match(type=["XKFS", "XKF4", "MSG"])) is not None:
                if m.get_type() == "XKF4" and m.C != 0:
                    continue
                log("df", **m.to_dict())
        log("end")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("case", choices=CASES)
    args = parser.parse_args()
    dest = args.folder.resolve()
    run(dest, args.case)
    from hil_gate import main

    raise SystemExit(main(dest / "events.jsonl"))
