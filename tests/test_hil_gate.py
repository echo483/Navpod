"""Offline checks of the verdict logic, not an assertion of flight success."""

import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from hil_gate import CASES, evaluate, load, mav
from rx_profile import profile


def recording(case):
    return load(ROOT / "docs/bringup" / f"14_{case}.jsonl.gz")


class Replay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.step = recording("step")

    def test_v36_rx_profiles(self):
        for variant in ("wide", "compact"):
            with self.subTest(variant=variant):
                events = load(ROOT / "docs/bringup" / f"17_{variant}.jsonl.gz")
                result = profile(events)
                for row in result["replays"]:
                    self.assertEqual(
                        (row["bytes"], row["frames"], row["resync"]), (99698, 2282, 90)
                    )
                    self.assertEqual((row["budget"], row["peak_bytes"]), (0, 15))
                    self.assertGreater(row["cycles_per_byte"], 0)
                with self.assertRaisesRegex(ValueError, "incomplete pair"):
                    profile(events[:-1])
                with self.assertRaisesRegex(ValueError, "TX coverage"):
                    profile([e for e in events if e.get("index") != 0])

    def test_v35_live(self):
        for case in ("flood", "step"):
            result = evaluate(load(ROOT / "docs/bringup" / f"16_{case}.jsonl.gz"))
            board = result["board"]
            self.assertEqual(board["sent"], board["accepted"])
            self.assertTrue(board["clean_boot_uart"])
            self.assertIn("attachment discontinuity", result["failures"])
            if case == "flood":
                self.assertEqual(result["failures"], ["attachment discontinuity"])
            else:
                self.assertIn("step: failsafe", result["failures"])
                self.assertIn("step: simulated excursion", result["failures"])

    def test_v35_continuous_port(self):
        # Offline verification only. TX indexes refer to the earlier flood recording.
        source = [e for e in recording("flood") if e["event"] == "tx"]
        expected = sum(e["n"] for e in source)
        events = load(ROOT / "docs/bringup/16_exact.jsonl.gz")
        self.assertEqual(events[-1]["event"], "end")
        parser = mav.MAVLink(None)
        parser.robust_parsing = True
        counters, commands, writes = [], [], []
        seq = None
        for e in events:
            if e["event"] == "phase" and e["name"] == "replay":
                counters.append([])
                writes.append([])
            if e["event"] == "tx":
                writes[-1].append(e["index"])
            if e["event"] != "rx":
                continue
            for m in parser.parse_buffer(bytes.fromhex(e["wire"])) or []:
                if not counters:  # Separate initial attachment from both trials.
                    continue
                self.assertNotEqual(m.get_type(), "BAD_DATA")
                self.assertEqual((m.get_srcSystem(), m.get_srcComponent()), (1, 191))
                if seq is not None:
                    self.assertEqual(m.get_seq(), (seq + 1) % 256)
                seq = m.get_seq()
                if m.get_type() == "COMMAND_LONG" and m.command == 42007:
                    commands.append(m.param1)
                if m.get_type() == "NAMED_VALUE_FLOAT" and m.name == "rx_frames":
                    counters[-1].append(m.value)
        self.assertEqual(writes, [list(range(len(source)))] * 2)
        self.assertEqual(commands, [2, 1, 2, 1])
        self.assertEqual([r[-1] - r[0] for r in counters], [expected, expected])

    def test_ack_is_not_source(self):
        events = [e for e in self.step if e.get("mavpackettype") != "XKFS"]
        self.assertIn("step: XKFS core 0", evaluate(events)["failures"])

    def test_rejected_ack(self):
        events = [dict(e, result=1) if e["event"] == "ack" else e for e in self.step]
        self.assertIn("step: command/ACK order", evaluate(events)["failures"])

    def test_incomplete(self):
        self.assertFalse(evaluate(self.step[:-1])["passed"])
        self.assertFalse(evaluate([])["passed"])

    def test_missing_health(self):
        result = evaluate([e for e in self.step if e["event"] != "rx"])
        self.assertIn("board: missing health", result["failures"])

    def test_transient_and_stall(self):
        # Synthetic mutation: valid checksums, unchanged sequence numbers.
        p = mav.MAVLink(None)
        p.robust_parsing = True
        tx = mav.MAVLink(None, srcSystem=1, srcComponent=191)
        events = []
        for e in self.step:
            if e["event"] != "rx":
                events.append(e)
                continue
            for m in p.parse_buffer(bytes.fromhex(e["wire"])) or []:
                if m.get_type() == "BAD_DATA":
                    continue
                if m.get_type() == "NAMED_VALUE_FLOAT":
                    if m.name == "wdg_kicks":
                        m.value = 10
                    if 30 < e["t"] < 31 and m.name in (
                        "rx_ovr",
                        "spi_err",
                        "tim_dr_us",
                    ):
                        m.value = 5000
                tx.seq = m.get_seq()
                events.append(dict(e, wire=m.pack(tx).hex()))
        self.assertTrue(
            {"deadline", "wdg_kicks", "rx_ovr", "spi_err"}
            <= set(evaluate(events)["failures"])
        )

    def test_observed_failures(self):
        for case in CASES:
            with self.subTest(case=case):
                result = evaluate(recording(case))
                self.assertFalse(result["passed"])
                self.assertEqual(result[case]["sources"], {0: [0, 1, 0], 1: [0, 1, 0]})
                self.assertEqual(result[case]["bad_pairs"], 5)
                self.assertIn("attachment discontinuity", result["failures"])
                self.assertEqual(max(result["board"]["maxima"].values()), 0)

    @unittest.skipUnless(
        "NAVPOD_PARSER" in os.environ, "CTest supplies host executable"
    )
    def test_parser_accounting(self):
        for case in CASES:
            events = recording(case)
            wire = b"".join(
                bytes.fromhex(e["wire"]) for e in events if e["event"] == "tx"
            )
            raw = subprocess.check_output(
                [os.environ["NAVPOD_PARSER"], "--replay"], input=wire
            )
            stats = json.loads(raw)
            board = evaluate(events)["board"]
            self.assertEqual(stats["accepted"], board["sent"])
            expected = bytearray()
            for event in events:
                if event["event"] != "tx":
                    continue
                data = bytes.fromhex(event["wire"])
                if event["kind"] == "burst":
                    data = data[data[1] + 12 + 10 + 13 :]
                expected.extend(data)
            actual = subprocess.check_output(
                [os.environ["NAVPOD_PARSER"], "--accepted"], input=wire
            )
            self.assertTrue(actual == expected, f"{case}: accepted stream differs")
            if case == "flood":
                # Remove just the truncated prefix, preserving CRC and incompat faults.
                control = bytearray()
                for e in events:
                    if e["event"] != "tx":
                        continue
                    data = bytes.fromhex(e["wire"])
                    if e["kind"] == "burst":
                        offset = data[1] + 12 + 10
                        data = data[:offset] + data[offset + 13 :]
                    control.extend(data)
                clean = json.loads(
                    subprocess.check_output(
                        [os.environ["NAVPOD_PARSER"], "--replay"], input=control
                    )
                )
                self.assertEqual(clean["accepted"], board["sent"])
            self.assertEqual(stats["crc_errors"] > 0, case == "flood")


if __name__ == "__main__":
    unittest.main()
