"""Replay the bench trace without a serial device or simulator."""

import gzip
import json
import math
import sys
from collections import defaultdict
from itertools import groupby, pairwise
from pathlib import Path

from hil_run import CASES, CMD, POS, VEL
from hil_sitl import PARAMS, STREAMS, digest
from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mav

ZERO = ["rx_ovr", "tx_ovr", "ring_ovr", "dr_late", "spi_err", "dma_err", "sens_err"]
REQUIRED = ZERO + [
    "wdg_kicks",
    "tim_dr_us",
    "rx_frames",
    "uart_err",
    "ew_state",
    "sens_state",
    "bmp_n",
    "mag_n",
]
THRESHOLD = 0.35 * math.sqrt(13.82)


def load(path):
    with (gzip.open if str(path).endswith(".gz") else open)(path, "rt") as f:
        events = [json.loads(line) for line in f]
    # Enrich completed local recordings with simulator truth from the exact BIN.
    # Compressed archives already contain these records and need no sidecars.
    if Path(path).suffix == ".jsonl" and events and events[-1]["event"] == "end":
        for meta in [e for e in events if e["event"] == "dataflash"]:
            binary = Path(path).parent / "logs" / Path(meta["file"]).name
            if digest(binary) != meta["sha256"]:
                raise ValueError("changed DataFlash")
            db = mavutil.mavlink_connection(str(binary))
            truth = []
            while (m := db.recv_match(type="SIM")) is not None:
                truth.append(
                    {"event": "truth", "TimeUS": m.TimeUS, "lat": m.Lat, "lon": m.Lng}
                )
            events[-1:-1] = truth
    return events


def health(events, errors):
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    # Keep all bytes. Distinguish VCP backlog during the first 250 ms of idle
    # from a steady failure; neither is allowed to turn a strict run green.
    cutoff = next(e["t"] for e in events if e["event"] == "phase") + 0.25
    startup_errors = 0
    startup_rows = []
    seq = None
    rows = defaultdict(dict)
    commands = []
    attachment = 0
    for e in events:
        if e["event"] != "rx":
            continue
        for m in parser.parse_buffer(bytes.fromhex(e["wire"])) or []:
            k = m.get_type()
            if k == "BAD_DATA":
                if e["t"] < cutoff:
                    startup_errors += 1
                    attachment += len(m.get_msgbuf())
                else:
                    errors.add("board CRC/framing")
                continue
            if (m.get_srcSystem(), m.get_srcComponent()) != (1, 191):
                errors.add("board ID")
            if seq is not None and (m.get_seq() - seq) % 256 != 1:
                if e["t"] < cutoff:
                    startup_errors += 1
                else:
                    errors.add("board sequence")
            seq = m.get_seq()
            if k == "COMMAND_LONG" and m.command == CMD:
                commands.append(m.param1)
            if k != "NAMED_VALUE_FLOAT":
                continue
            if e["t"] < cutoff:
                startup_rows.append(m.time_boot_ms)
                continue
            row = rows[m.time_boot_ms]
            if m.name in row:
                errors.add("duplicate key")
            row[m.name] = m.value
            if m.name in ZERO and m.value != 0:
                errors.add(m.name)
            if m.name == "tim_dr_us" and not 0 < m.value < 5000:
                errors.add("deadline")
            if m.name == "sens_state" and m.value != 273:
                errors.add("sensors")
    if startup_errors or any(b - a > 510 or b < a for a, b in pairwise(startup_rows)):
        errors.add("attachment discontinuity")
    if commands != [e["src"] for e in events if e["event"] == "cmd"]:
        errors.add("command trace")
    if (
        not rows
        or not startup_rows
        or not 0 <= next(iter(rows)) - startup_rows[-1] <= 510
    ):
        errors.add("attachment boundary")
    rx_times = [e["t"] for e in events if e["event"] == "rx"]
    drain = next(
        e["t"] for e in events if e["event"] == "phase" and e["name"] == "drain"
    )
    if (
        not rx_times
        or rx_times[-1] < drain + 2.5
        or any(b - a > 0.5 for a, b in pairwise(rx_times))
    ):
        errors.add("board coverage")
    if len(rows) < 10 or any(not 490 <= b - a <= 510 for a, b in pairwise(rows)):
        errors.add("report cadence/reset")
    full = list(rows.values())[1:-1]
    if not full or any(not set(REQUIRED) <= r.keys() for r in full):
        raise ValueError("missing health")
    for key in ("wdg_kicks", "bmp_n", "mag_n"):
        if any(not b[key] > a[key] for a, b in pairwise(full)):
            errors.add(key)
    uart = [r["uart_err"] for r in rows.values() if "uart_err" in r]
    if not all(math.isfinite(v) for r in full for k, v in r.items() if k in REQUIRED):
        errors.add("nonfinite board value")
    if not any(r["ew_state"] == 2 for r in full):
        errors.add("no denied state")
    if any(uart):
        errors.add("nonzero boot UART counter")
    if len(set(uart)) != 1:
        errors.add("new UART error")
    sent = sum(e["n"] for e in events if e["event"] == "tx")
    got = full[-1]["rx_frames"] - full[0]["rx_frames"]
    if got != sent:
        errors.add("valid frame accounting")
    if full[0]["ew_state"] != 0 or full[-1]["ew_state"] != 0:
        errors.add("not nominal")
    return {
        "reports": len(full),
        "startup_bad_bytes": attachment,
        "startup_errors": startup_errors,
        "startup_ms": [startup_rows[0], startup_rows[-1]] if startup_rows else [],
        "trailing": parser.buf_len(),
        "uart": [uart[0], uart[-1]],
        "clean_boot_uart": not any(uart),
        "sent": sent,
        "accepted": got,
        "kicks": [full[0]["wdg_kicks"], full[-1]["wdg_kicks"]],
        "tim_dr_us": [full[0]["tim_dr_us"], max(r["tim_dr_us"] for r in full)],
        "maxima": {k: max(r[k] for r in full) for k in ZERO},
    }


def pairs(events):
    for e in events:
        if e["event"] != "tx" or e["kind"] != "pair":
            continue
        a, f, g = mav.MAVLink(None).parse_buffer(bytes.fromhex(e["wire"]))
        angle = math.radians(g.cog * 0.01) - a.yaw
        residual = math.hypot(
            0.01 * g.vel * math.cos(angle) - f.flow_comp_m_x,
            0.01 * g.vel * math.sin(angle) - f.flow_comp_m_y,
        )
        yield e["t"], f.quality, residual, g.vel * 0.01, g.time_usec


def displacement(truth, gps, trip):
    # Local tangent approximation. GPS_RAW_INT timestamp is not delay corrected.
    def nearest(g):
        p = min(truth, key=lambda e: abs(e["TimeUS"] - g["time_usec"]))
        if abs(p["TimeUS"] - g["time_usec"]) > 150000:
            raise ValueError("SIM time gap")
        return p

    def distance(a, b):
        return 6371000 * math.hypot(
            math.radians(a["lat"] - b["lat"]),
            math.cos(math.radians(a["lat"])) * math.radians(a["lon"] - b["lon"]),
        )

    origin = nearest(gps[0])
    g = next(e for e in reversed(gps) if e["t"] <= trip)
    p = nearest(g)
    return {
        "sim_travel_at_request_m": distance(origin, p),
        "gps_sim_at_request_m": distance(
            p, {"lat": g["lat"] * 1e-7, "lon": g["lon"] * 1e-7}
        ),
        "sim_peak_m": max(
            distance(origin, s)
            for s in truth
            if origin["TimeUS"] <= s["TimeUS"] <= gps[-1]["time_usec"]
        ),
    }


def episode(name, events, df, start, fault, clear, end, errors):
    def require(ok, reason):
        if not ok:
            errors.add(name + ": " + reason)

    sim = defaultdict(list)
    for e in events:
        if e["event"] == "sim":
            sim[e["mavpackettype"]].append(e)
    for k in STREAMS:
        times = [start] + [e["t"] for e in sim[k]] + [end]
        require(max(b - a for a, b in pairwise(times)) < 0.6, k + " gap")
    nav = sim["LOCAL_POSITION_NED"]
    pos = max(math.hypot(e["x"] - nav[0]["x"], e["y"] - nav[0]["y"]) for e in nav)
    speed = max(math.hypot(e["vx"], e["vy"]) for e in nav)
    require(pos < 5 and speed < 2, "hover envelope")
    require(
        all(e["base_mode"] & 128 and e["custom_mode"] == 4 for e in sim["HEARTBEAT"])
        and len(sim["HEARTBEAT"]) > 5,
        "guided",
    )
    failsafes = [
        e["text"] for e in sim["STATUSTEXT"] if "failsafe" in e["text"].lower()
    ]
    require(not failsafes, "failsafe")
    require(
        all(math.isfinite(e[k]) for e in nav for k in ("x", "y", "vx", "vy")),
        "nonfinite navigation",
    )
    flags = [e["flags"] for e in sim["EKF_STATUS_REPORT"]]
    require(
        all(
            f & 3 == 3 and not f & (mav.EKF_CONST_POS_MODE | mav.EKF_UNINITIALIZED)
            for f in flags
        )
        and all(f & 16 for f in flags[-5:]),
        "EKF health",
    )
    seq = [e for e in events if e["event"] in ("cmd", "ack")]
    cmds = [e for e in seq if e["event"] == "cmd" and not e["confirmation"]]
    require(
        [c["src"] for c in cmds] == [2, 1]
        and all(
            a["event"] == "cmd" and b["event"] == "ack" and b["result"] == 0
            for a, b in zip(seq[::2], seq[1::2], strict=True)
        ),
        "command/ACK order",
    )
    trip, back = cmds
    require(fault < trip["t"] < clear < back["t"] < end, "command phase")
    sources = {}
    for core in (0, 1):
        samples = [
            d
            for d in df
            if d["mavpackettype"] == "XKFS"
            and d["C"] == core
            and nav[0]["time_boot_ms"] <= d["TimeUS"] / 1000 <= nav[-1]["time_boot_ms"]
        ]
        trace = [
            (k, next(group)["TimeUS"] / 1000)
            for k, group in groupby(samples, key=lambda d: d["SS"])
        ]
        sources[core] = [k for k, _ in trace]
        require(
            sources[core] == [0, 1, 0]
            and all(0 <= ms - c["ms"] < 600 for (_, ms), c in zip(trace[1:], cmds))
            and len(samples) > 5 * (end - start)
            and all(
                0 < b["TimeUS"] - a["TimeUS"] < 500000 for a, b in pairwise(samples)
            ),
            "XKFS core " + str(core),
        )
    texts = [e["text"] for e in sim["STATUSTEXT"] if trip["t"] <= e["t"] < back["t"]]
    flow = any("fusing optical flow" in x for x in texts)
    require(flow, "no flow fusion onset")
    inputs = list(pairs(events))
    require(
        len(inputs) > 5 * (end - start)
        and all(b[4] > a[4] for a, b in pairwise(inputs)),
        "raw GPS cadence",
    )
    before = [p for p in inputs if fault <= p[0] <= trip["t"]]
    if name == "blackout":
        require(
            sum(p[1] < 50 for p in before) >= 10 and trip["t"] > fault + 3,
            "quality guard",
        )
    streak = []
    for p in before:
        if p[1] < 50:
            continue
        if p[2] > THRESHOLD:
            streak.append(p)
        else:
            streak = []
    require(len(streak) == 5, "bad-pair count")
    if name == "blackout":
        require(
            all(q < 50 for t, q, *_ in before if t < fault + 2.95)
            and sum(q >= 50 for _, q, *_ in before) == 5,
            "restore count",
        )
    require(
        # A hovering controller can oppose a slow bias; scalar GPS speed is
        # not the injected velocity. Check position against SIM below instead.
        (name == "ramp" or before[-1][3] > 4) and inputs[-1][3] < 1,
        "raw GPS response",
    )
    clean = 0
    for t, q, r, _, _ in inputs:
        if trip["t"] < t < back["t"] and q >= 50:
            clean = clean + 1 if r <= THRESHOLD else 0
    require(clean == 50, "clean-pair count")
    result = {
        "clean_pairs": clean,
        "raw_speed_at_trip_mps": before[-1][3],
        "max_xy_m": pos,
        "max_speed_mps": speed,
        "flags": sorted(set(flags)),
        "failsafes": failsafes,
        "end_mode": sim["HEARTBEAT"][-1]["custom_mode"],
        "last_z_m": nav[-1]["z"],
        "sources": sources,
        "flow_onset": flow,
        "trip_s": trip["t"] - fault,
        "return_s": back["t"] - clear,
        "bad_pairs": len(streak),
        "blind_pairs": sum(p[1] < 50 for p in before),
        "acks": len(seq) // 2,
    }
    if name == "ramp":
        changes = [
            (e["t"], e["value"])
            for e in events
            if e["event"] == "set" and e["name"] == VEL and e["t"] <= trip["t"]
        ]
        result.update(
            setpoint_at_request_mps=changes[-1][1],
            first_streak_mps=streak[0][2],
            trip_residual_mps=before[-1][2],
            commanded_drift_m=sum(
                v * (u - t) for (t, v), (u, _) in pairwise(changes + [(trip["t"], 0)])
            ),
        )
    if name == "flood":
        bursts = [e for e in events if e.get("kind") == "burst"]
        require({e["n"] for e in bursts} == {8, 16, 24}, "burst coverage")
        result.update(
            bursts=len(bursts),
            offered_Bps=[
                sum(
                    len(bytes.fromhex(e["wire"]))
                    for e in events
                    if e["event"] == "tx"
                    and fault + 3 * i <= e["t"] < fault + 3 * (i + 1)
                )
                / 3
                for i in range(3)
            ],
        )
    return result


def evaluate(events):
    errors = set()
    report = {}
    try:
        if events[-1]["event"] != "end":
            raise ValueError("incomplete run")
        try:
            report["board"] = health(events, errors)
        except (ValueError, IndexError, KeyError, StopIteration) as exc:
            errors.add(f"board: {exc}")
        reads = {e["name"]: e["value"] for e in events if e["event"] == "read"}
        if not all(math.isclose(reads[k], v, abs_tol=1e-5) for k, v in PARAMS.items()):
            errors.add("configuration")
        case = events[0]["case"]
        for key in (POS, VEL):
            values = [
                e["value"] for e in events if e["event"] == "set" and e["name"] == key
            ]
            echoes = [
                e["value"] for e in events if e["event"] == "echo" and e["name"] == key
            ]
            if key == POS:
                expected = [0.00001, 0] if case == "step" else [0]
            else:
                expected = (
                    [i / 20 for i in range(50)] + [0] if case == "ramp" else [6, 0]
                )
            if (
                values != expected
                or len(values) != len(echoes)
                or not all(
                    math.isclose(a, b, rel_tol=1e-5) for a, b in zip(values, echoes)
                )
            ):
                errors.add(key)
        phases = [e for e in events if e["event"] == "phase"]
        if [e["name"] for e in phases] != [
            "idle",
            "baseline",
            case,
            "recover",
            "drain",
        ]:
            raise ValueError("phase order")
        df = [e for e in events if e["event"] == "df"]
        times = [e["t"] for e in phases[1:]]
        if case not in CASES or any(
            abs(b - a - desired) > 0.25
            for (a, b), desired in zip(pairwise(times), (7, CASES[case], 12))
        ):
            raise ValueError("phase duration")
        subset = [e for e in events if times[0] <= e.get("t", -1) < times[-1]]
        report[case] = episode(case, subset, df, *times, errors)
        truth = [e for e in events if e["event"] == "truth"]
        gps = [e for e in subset if e.get("mavpackettype") == "GPS_RAW_INT"]
        if not truth or any(
            not 0 < b["TimeUS"] - a["TimeUS"] < 500000
            for a, b in pairwise(truth)
            if gps[0]["time_usec"] <= a["TimeUS"] <= gps[-1]["time_usec"]
        ):
            raise ValueError("missing SIM truth")
        report[case].update(displacement(truth, gps, times[1] + report[case]["trip_s"]))
        if report[case]["gps_sim_at_request_m"] < 1:
            errors.add(case + ": no GPS position offset")
        if report[case]["sim_peak_m"] >= 5:
            errors.add(case + ": simulated excursion")
    except (IndexError, ValueError, KeyError, StopIteration) as exc:
        errors.add(str(exc))
    return dict(passed=not errors, failures=sorted(errors), **report)


def main(path):
    try:
        events = load(path)
        result = evaluate(events)
        if (
            path.suffix == ".jsonl"
            and events
            and events[-1]["event"] == "end"
            and not path.with_suffix(".jsonl.gz").exists()
        ):
            with gzip.open(path.with_suffix(".jsonl.gz"), "xt") as archive:
                for e in events:
                    print(
                        json.dumps(e, separators=(",", ":"), allow_nan=False),
                        file=archive,
                    )
    except (ValueError, OSError, EOFError, TypeError) as exc:
        result = {"passed": False, "failures": [str(exc)]}
    output = json.dumps(result, indent=2, allow_nan=False)
    if path.suffix == ".jsonl" and not path.with_name("verdict.json").exists():
        with path.with_name("verdict.json").open("x") as file:
            print(output, file=file)
    print(output)
    return int(not result["passed"])


if __name__ == "__main__":
    raise SystemExit(main(Path(sys.argv[1])))
