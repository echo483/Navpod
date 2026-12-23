"""Offline report for the two-window UART replay (no simulator or board)."""

import contextlib
import io
import json
import sys
from collections import defaultdict
from pathlib import Path

from hil_gate import ZERO, load, mav
from stationary import summarize, window


def profile(events):
    source = Path(__file__).resolve().parents[1] / "docs/bringup/14_flood.jsonl.gz"
    tx = [e for e in load(source) if e["event"] == "tx"]
    recoveries = sum(e["kind"] == "burst" for e in tx)
    expected = sum(e["n"] for e in tx)
    size = sum(len(bytes.fromhex(e["wire"])) for e in tx)
    trials = []
    prefix = bytearray()
    markers = [i for i, e in enumerate(events) if e.get("name") == "replay"]
    if len(markers) != 2 or events[-1]["event"] != "end":
        raise ValueError("incomplete pair")
    for e in events[: markers[0]]:
        if e["event"] == "rx":
            prefix.extend(bytes.fromhex(e["wire"]))
    parser = mav.MAVLink(None)
    parser.robust_parsing = True
    attach_errors = sum(
        m.get_type() == "BAD_DATA" for m in parser.parse_buffer(prefix) or []
    )
    previous = None
    for a, b in zip(markers, [markers[1], len(events)], strict=True):
        segment = events[a:b]
        writes = [e for e in segment if e["event"] == "tx"]
        if [e["index"] for e in writes] != list(range(len(tx))):
            raise ValueError("TX coverage")
        raw = b"".join(bytes.fromhex(e["wire"]) for e in segment if e["event"] == "rx")
        with contextlib.redirect_stdout(io.StringIO()):
            frames, _ = window(raw, prefix)
            issues = summarize(frames)
        if issues:
            raise ValueError(issues)
        if previous is not None and (frames[0].get_seq() - previous) % 256 != 1:
            raise ValueError("inter-trial sequence gap")
        previous = frames[-1].get_seq()
        commands = [m for m in frames if m.get_type() == "COMMAND_LONG"]
        requests = []
        confirmation = 0
        for m in commands:
            if m.confirmation == 0:
                requests.append(m.param1)
                confirmation = 0
            if (
                m.command != 42007
                or not requests
                or m.param1 != requests[-1]
                or m.confirmation != confirmation
            ):
                raise ValueError("invalid command or retry")
            confirmation += 1
        if requests != [2, 1]:
            raise ValueError("unexpected source requests")
        prefix.extend(raw)
        reports = defaultdict(dict)
        for m in frames:
            if m.get_type() == "NAMED_VALUE_FLOAT":
                reports[m.time_boot_ms][m.name] = m.value
        rows = list(reports.values())[1:-1]
        if not rows or any(len(r) != 45 for r in rows):
            raise ValueError("snapshot coverage")

        for r in rows:
            if (
                any(r[k] != 0 for k in ZERO + ["uart_err", "uart_flags", "sens_skip"])
                or not 0 < r["tim_dr_us"] < 5000
                or not 0 <= r["rx_hwm"] <= 511
                or r["rx_n"] < 0
                or (r["rx_n"] > 0 and (r["rx_cpb"] <= 0 or r["rx_max_us"] <= 0))
            ):
                raise ValueError("invalid RX telemetry")

        def delta(key, samples=rows):
            values = [r[key] for r in samples]
            if values != sorted(values):
                raise ValueError(f"counter regressed: {key}")
            return values[-1] - values[0]

        n = sum(r["rx_n"] for r in rows)
        if (
            n != size
            or delta("rx_frames") != expected
            or delta("rx_resync") != recoveries
        ):
            raise ValueError(
                ("RX accounting", n, delta("rx_frames"), delta("rx_resync"))
            )
        trials.append(
            {
                "retries": len(commands) - len(requests),
                "bytes": n,
                "frames": delta("rx_frames"),
                "resync": delta("rx_resync"),
                "budget": delta("rx_budget"),
                "peak_bytes": max(r["rx_hwm"] for r in rows),
                "max_us": max(r["rx_max_us"] for r in rows),
                "cycles_per_byte": sum(r["rx_n"] * r["rx_cpb"] for r in rows) / n,
                "release_record_us": max(r["tim_dr_us"] for r in rows),
                "reports": len(rows),
                "max_write_lag_ms": max(e["lag"] for e in writes) * 1000,
            }
        )
    return {"attachment_bad_events": attach_errors, "replays": trials}


if __name__ == "__main__":
    print(json.dumps(profile(load(sys.argv[1])), indent=2))
