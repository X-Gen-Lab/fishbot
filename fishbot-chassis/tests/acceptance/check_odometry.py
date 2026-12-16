"""Synthetic FB1 records for the T08 bridge. No connection to a device."""
import base64
from contextlib import redirect_stderr, redirect_stdout
import csv
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zlib

import odometry as od
from tools.telemetry import protocol as fb


DEVICE = b"abcdefghijklmnop"
GOALS = dict(forward=2, lateral=1, turn=360)
SIGN = dict(forward=(1, -1, 1, -1), lateral=(-1, -1, 1, 1),
            turn=(-1, -1, -1, -1))


def frame(key, seq, boot_id, tx, **values):
    payload = bytearray()
    for name, field in fb.PAYLOADS[key][1]:
        if name in values:
            value = values[name]
            fields = value if isinstance(value, tuple) else (value,)
            payload.extend(field.pack(*fields))
        else:
            payload.extend(bytes(field.size))
    body = fb.HEADER.pack(1, key, len(payload), boot_id, seq, tx) + payload
    data = fb.decode_line(fb.PREFIX + base64.b64encode(
        body + fb.CRC.pack(zlib.crc32(body))))
    return dict(data, quality=[], frame_gap=0, segment=0)


def records(mode="forward", boot=1, goal=None, device=DEVICE):
    checksum, steps, arm, _ = od.geometry()
    yield frame(1, 1, boot, 5000, device_id=device, git=b"a" * 40,
                fw=b"1.1.0", sdk=b"v6.1.1", config=checksum.encode(),
                board=b"4WD V2", period_us=10000, mode=1)
    length = GOALS[mode] if goal is None else goal
    meters = math.radians(length) * arm if mode == "turn" else length
    count = round(meters / steps[0])
    # The first frame starts at a cached sample. Idle for 150 ms at both
    # ends. All wheel pairs cross one modulo boundary during the run.
    for i in range(168):
        ts = 50000 * (i + 1)
        k = max(0, min(160, i - 3))
        running = 3 < i < 164
        raw = tuple((-3 * s + round(k * count / 160) * s) % 2**32
                    for s in SIGN[mode])
        yield frame(2, 12 + i, boot, ts + 1500, release=ts, cycle=ts // 10000,
                    start=ts, end=ts + 100, sample_us=ts + 500, raw_counts=raw,
                    boot=3, state=3 if running else 1, raw_valid=15, valid=15,
                    write_mask=15 if running else 0,
                    applied_ticks=(50,) * 4 if running else (0,) * 4,
                    flags=519 if running else 55)


def write(path, rows):
    lines = ((json.dumps(row) + "\n").encode() for row in rows)
    path.write_bytes(b"".join(lines))
    return path


def table(path, keys, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(keys)
        writer.writerows(rows)
    return path


class TestOdometry(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.log = self.folder / "records.jsonl"

    def test_wheel_projection_and_unwrapped_yaw(self):
        for mode in od.AXES:
            for target in (GOALS[mode], -GOALS[mode], GOALS[mode] * 2):
                result = od.estimate(write(
                    self.log, records(mode, goal=target)))
                for motion, axis in od.AXES.items():
                    self.assertAlmostEqual(result[axis],
                                           target if mode == motion else 0,
                                           delta=.012 if motion == "turn"
                                           else .00004)

    def test_corrupt_or_incomplete(self):
        rows = list(records())
        for field, value in (("crc32", 0), ("quality", ["error"]),
                             ("segment", 1), ("frame_gap", 1), ("raw_valid", 0),
                             ("fresh", False), ("odom_valid", False),
                             ("boot_id", 2), ("raw_counts", [0, 0, 0, 0])):
            with self.subTest(field=field):
                entry = dict(rows[17], **{field: value})
                write(self.log, rows[:17] + [entry] + rows[18:])
                self.assertRaises(ValueError, od.estimate, self.log)
        other = list(records(boot=2))
        faster = list(records(goal=15))
        write(self.log, rows)
        self.log.write_bytes(self.log.read_bytes()[:-1])
        self.assertRaises(ValueError, od.estimate, self.log)
        for invalid in [rows[1:], rows[:-3], rows[:1] + rows[4:],
                        rows[:17] + rows[18:], rows[:17] + rows[16:],
                        rows[:17] + other[17:], faster]:
            self.assertRaises(ValueError, od.estimate, write(self.log, invalid))

    def test_independent_references(self):
        plan = self.folder / "runs.csv"
        with patch.object(sys, "argv", ["odometry", "template"]):
            with plan.open("w", encoding="utf-8") as stream:
                with redirect_stdout(stream):
                    self.assertEqual(od.main(), 0)
        rows, _ = od.table(plan, od.RUNS)
        for boot, row in enumerate(rows, 1):
            path = self.folder / row["records"]
            path.parent.mkdir()
            mode = row["mode"]
            write(path, records(mode, boot))
            trace = [[row["capture_id"], "external", DEVICE.hex(), boot, mode,
                      50100 + 1670000 * n, GOALS[mode] * n / 5]
                     for n in range(6)]
            ref = table(self.folder / row["reference"], od.TRACE, trace)
        out = self.folder / "review"
        args = ["odometry", "verify", str(plan), "--out", str(out)]
        with patch.object(sys, "argv", args), redirect_stderr(io.StringIO()), \
                redirect_stdout(io.StringIO()):
            self.assertEqual(od.main(), 0)
            self.assertRaises(FileExistsError, od.main)
        report = json.loads((out / "review.json").read_text())
        self.assertTrue(report["t08_within_limits"])
        self.assertFalse(report["hardware_accepted"])
        self.assertEqual(len(od.table(out / "T08.csv", od.BENCH)[0]), 9)
        for idx, value in ((0, "unknown"), (1, "wheel"), (2, "abc"),
                           (3, "1"), (4, "forward"), (5, "1"),
                           (6, "NaN"), (6, "Infinity"), (6, "0")):
            altered = [r[:] for r in trace]
            altered[-1][idx] = value
            table(ref, od.TRACE, altered)
            self.assertRaises(ValueError, od.verify, plan)
        table(ref, od.TRACE, [trace[0], trace[-1]])
        self.assertRaises(ValueError, od.verify, plan)
        table(ref, od.TRACE, trace)
        for changes in (dict(trial="2"), dict(capture_id="turn-1"),
                        dict(records="../another/records.jsonl"),
                        dict(records=rows[-2]["records"])):
            changed = [*rows[:-1], dict(rows[-1], **changes)]
            table(plan, od.RUNS, [r.values() for r in changed])
            self.assertRaises(ValueError, od.verify, plan)
        table(plan, od.RUNS, [r.values() for r in rows])
        write(path, records(mode, boot, device=b"x" * 16))
        self.assertRaises(ValueError, od.verify, plan)
        write(path, records(mode, boot, -360))
        self.assertRaises(ValueError, od.verify, plan)
        write(path, records(mode, boot, 340))
        with redirect_stderr(io.StringIO()):
            self.assertFalse(od.verify(plan)["t08_within_limits"])


if __name__ == "__main__":
    unittest.main()
