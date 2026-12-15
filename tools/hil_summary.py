"""Summarize one complete telemetry run; no interpolation of missing reports."""

import argparse
import gzip
import json
from collections import Counter, defaultdict
from itertools import pairwise
from pathlib import Path
from statistics import median


def summarize(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt") as stream:
        events = [json.loads(line) for line in stream]
    if not events or events[-1]["event"] != "end":
        raise ValueError("Incomplete capture")
    phases = [e for e in events if e["event"] == "phase"]
    errors = [
        "dr_late",
        "ring_ovr",
        "rx_ovr",
        "tx_ovr",
        "uart_err",
        "spi_err",
        "dma_err",
    ]
    maxima = ["isr_max_us", "dr_wcet_us", "tim_dr_us", "e2e_max_us", "ring_hwm"]
    required = set(errors + maxima + ["rx_frames"])
    if [p["name"] for p in phases] not in (
        ["idle", "low", "high", "cooldown"],
        ["idle", "high", "low", "cooldown"],
    ):
        raise ValueError("Unexpected phase sequence")
    cutoff = phases[0]["s"] + 2
    bad = [e for e in events if e["event"] == "bad"]
    print(
        "Parser events before / after 2 s warmup:",
        sum(e["s"] < cutoff for e in bad),
        sum(e["s"] >= cutoff for e in bad),
        Counter(e["reason"] for e in bad),
    )
    print(
        "SITL interval ACK results:",
        [e["result"] for e in events if e["event"] == "ack" and e["command"] == 511],
    )
    reports = defaultdict(dict)
    for e in events:
        if e["s"] >= cutoff and e["event"] == "metric":
            row = reports[e["ms"]]
            row.setdefault("s", e["s"])
            row[e["key"]] = e["value"]
    rows = [(ms, r) for ms, r in reports.items() if required <= r.keys()]
    if any(b[0] <= a[0] for a, b in pairwise(rows)):
        raise ValueError("Board time discontinuity after warmup")
    if len(rows) < 2:
        raise ValueError("No usable report pairs")
    gaps = Counter(b[0] - a[0] for a, b in pairwise(rows))
    print(
        "Complete analysis rows:",
        len(rows),
        "other rows:",
        len(reports) - len(rows),
        "board intervals ms:",
        gaps,
    )
    print("First/last board ms:", rows[0][0], rows[-1][0])
    print("Maxima: first and last cumulative readings, not local maxima")
    for phase, end in zip(phases, phases[1:] + [events[-1]]):
        tx = [
            e for e in events if e["event"] == "tx" and phase["s"] <= e["s"] < end["s"]
        ]
        subset = [r for _, r in rows if phase["s"] + 1 <= r["s"] < end["s"] - 1]
        if len(subset) < 2:
            raise ValueError("Too few interior samples")
        a, b = subset[0], subset[-1]
        print(
            phase["name"],
            "sent",
            len(tx),
            "inner RX/s (host clock)",
            round((b["rx_frames"] - a["rx_frames"]) / (b["s"] - a["s"]), 2),
            {k: (round(a[k], 3), round(b[k], 3)) for k in maxima},
        )
        if len(tx) > 1:
            intervals = [v["sim_ms"] - u["sim_ms"] for u, v in pairwise(tx)]
            print(
                " SITL source gaps ms min/median/max",
                min(intervals),
                median(intervals),
                max(intervals),
            )
    print(
        "All sent / board RX delta:",
        sum(e["event"] == "tx" for e in events),
        rows[-1][1]["rx_frames"] - rows[0][1]["rx_frames"],
    )
    print("Highest counters:", {k: max(r[k] for _, r in rows) for k in errors})
    for key in maxima:
        print(
            key,
            "changes",
            [
                (ms, round(r[key], 3))
                for (ms, r), (_, prev) in zip(rows[1:], rows)
                if r[key] != prev[key]
            ][:10],
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    summarize(parser.parse_args().capture)
