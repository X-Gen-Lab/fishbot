"""Synthetic stationary records and fail-closed regression. Never open UART."""

import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from imu_capture import COUNTERS, GRAVITY, analyze
from models import EvidenceGap


def stamp(frame, sequence, at):
    return dict(frame, frame_seq=sequence % 2**32, tx_us=at,
                segment=0, version=1, frame_gap=0, quality=[], boot_id=37)


def static(start=1000000, up=3, bias=130):
    # The first two frames are cached metadata. Frame continuity starts at
    # the cached sample, including a counter wrap after the first endpoints.
    values = [0] * 3
    values[abs(up)-1] = 16384 if up > 0 else -16384
    readings = [c * GRAVITY / 16384 for c in values]
    rows = [
        stamp(dict(kind="identity", board="4WD V2", period_us=10000,
                   git="a"*40, device_id="c"*32, config="d"*64, mode=1,
                   sdk="v6", fw="1.1.0", commissioned=0), -12, start - 10),
        stamp(dict.fromkeys(COUNTERS, 0) | {"kind": "health"}, -9, start - 2)
    ]
    for i in range(101):
        t = start + 50000 * i
        codes = [bias + i % 2, -10, 3]
        rows.append(stamp(dict(
            kind="sample", cycle=100 + 5*i, sample_us=t, end=t-300,
            boot=3, state=1, reason=1, fresh=True, odom_valid=True,
            commit_valid=True, disabled=True, off_requested=True,
            permitted=False, off_failed=False, timing_failed=False,
            write_mask=0, off_failed_mask=0, write_failed_mask=0,
            fault_write_mask=0, failed_wheel=0, raw_valid=15, valid=15,
            raw_counts=[0]*4, measured=[0]*4, applied_ticks=[0]*4,
            station_target=[0]*3, imu_kind=1, imu_seq=(5*i-3) % 2**32,
            sensor_valid=1, imu_us=t-2000, imu_status=0,
            accel=readings, accel_raw=values, gyro_raw=codes,
            gyro=[x * math.pi / (180 * 131) for x in codes]), i-5, t+200))
    return rows


class TestStatic(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def save(self, rows, label="a"):
        path = self.folder / label
        path.mkdir(exist_ok=True)
        (path / "records.jsonl").write_bytes(
            b"".join(json.dumps(row).encode() + b"\n" for row in rows))
        return path

    def test_holdout_is_not_used_for_fit(self):
        a = self.save(static())
        b = self.save(static(start=7000000, bias=133), "b")
        one = analyze("static", [a])
        both = analyze("static", [a / "records.jsonl", b])
        self.assertEqual(one["candidate"], both["candidate"])
        self.assertIsNone(one["candidate"]["body_xyz_from_chip"])
        self.assertEqual(one["candidate"]["chip_up"], "+z")
        self.assertFalse(both["commissioned"])
        self.assertGreater(one["windows"][0]["chip_std_radps"][0], 0)
        self.assertAlmostEqual(both["holdout"][0]["bias_delta_radps"][0],
                               math.pi / (60 * 131))
        self.assertGreater(both["holdout"][0]["rms_radps"], 0)

    def test_six_external_poses(self):
        def batch(axes):
            return [self.save(static(1000000 + i*6000000, axis), str(i))
                    for i, axis in enumerate(axes)]
        paths = batch([2, -2, -1, 1, 3, -3])
        params = analyze("six", paths)["candidate"]
        self.assertEqual(params["body_xyz_from_chip"], ["+y", "-x", "+z"])
        with self.assertRaises(EvidenceGap):
            analyze("six", paths[:-1])
        for axes in ([2, -2, 1, -1, 3, -3], [1, 1, 2, -2, 3, -3],
                     [1, -1, 2, -2, 3, -1]):
            with self.subTest(axes=axes), self.assertRaises(EvidenceGap):
                analyze("six", batch(axes))

    def test_six_with_independent_upright_bias(self):
        # Here the chip Y axis points up, so the input must follow the
        # fitted mapping, not the default orientation of a level IMU.
        paths = [self.save(static(7000000 + i*6000000, axis), str(i))
                 for i, axis in enumerate([3, -3, 1, -1, 2, -2])]
        default = analyze("six", paths)
        self.assertNotIn("bias_source", default["candidate"])
        for start in (1000000, 43000000):
            src = self.save(static(start, up=2, bias=151))
            fit = analyze("static", [src])
            report = analyze("six", paths, src / "records.jsonl")
            self.assertEqual(report["mode"], "six")
            self.assertEqual(default["windows"], report["windows"])
            self.assertEqual(default["candidate"], report["six_face_candidate"])
            self.assertEqual(report["bias_window"], fit["windows"][0])
            final = report["candidate"]
            self.assertEqual(final["bias_source"], "upright")
            self.assertEqual(final["body_xyz_from_chip"], ["+z", "+x", "+y"])
            self.assertEqual(final["chip_bias_radps"],
                             fit["candidate"]["chip_bias_radps"])
            sigma = report["bias_window"]["chip_std_radps"][0]
            self.assertAlmostEqual(final["se_bias_radps"][0],
                                   sigma / math.sqrt(101))

    def test_upright_bias_rejects_wrong_origin_or_pose(self):
        paths = [self.save(static(7000000 + i*6000000, axis), str(i))
                 for i, axis in enumerate([1, -1, 2, -2, 3, -3])]
        with self.assertRaises(EvidenceGap):
            analyze("static", [paths[4]], self.save(static()))
        with self.assertRaises(EvidenceGap):
            analyze("six", paths, paths[4])
        for start in (2000000, 5000000, 40500000):
            with self.subTest(start=start), self.assertRaises(EvidenceGap):
                analyze("six", paths, self.save(static(start)))
        for axis in (1, -3):
            with self.subTest(axis=axis), self.assertRaises(EvidenceGap):
                analyze("six", paths, self.save(static(up=axis)))
        for field, width in (("git", 40), ("device_id", 32), ("config", 64)):
            rows = static()
            rows[0][field] = "e"*width
            with self.subTest(field=field), self.assertRaises(EvidenceGap):
                analyze("six", paths, self.save(rows))
        rows = static()
        for r in rows[2:]:
            r.update(imu_kind=2,
                     accel=[c * GRAVITY * .000061 for c in r["accel_raw"]],
                     gyro=[c * math.pi * .00875 / 180 for c in r["gyro_raw"]])
        with self.assertRaisesRegex(EvidenceGap, "identity mismatch"):
            analyze("six", paths, self.save(rows))
        candidate = self.save([analyze("static", [paths[4]])])
        with self.assertRaisesRegex(EvidenceGap, "expected decoded"):
            analyze("six", paths, candidate)

    def test_sensor_and_state_failures(self):
        rows = static()
        original = rows[7]
        cases = [
            dict(boot_id=42), dict(quality=["frame_gap"]), dict(frame_gap=1),
            dict(frame_seq=11), dict(segment=1), dict(state=3),
            dict(disabled=False), dict(permitted=True), dict(off_failed=True),
            dict(raw_valid=7), dict(raw_counts=[0, 2, 0, 0]),
            dict(applied_ticks=[1]*4), dict(station_target=[1, 0, 0]),
            dict(imu_us=original["tx_us"]-50000),
            dict(imu_us=original["tx_us"]+1),
            dict(imu_seq=rows[6]["imu_seq"]), dict(imu_kind=2),
            dict(imu_status=1), dict(sensor_valid=0), dict(fresh=False),
            dict(gyro=[0.]*3), dict(accel_raw=[0, 0, 32767]),
            dict(accel_raw=[2000, 0, 16384],
                 accel=[2000*GRAVITY/16384, 0, GRAVITY]),
            dict(gyro_raw=[0, -700, 0], gyro=[0, -700*math.pi/(180*131), 0]),
        ]
        for changes in cases:
            rows[7] = dict(original, **changes)
            with self.subTest(changes=changes), self.assertRaises(EvidenceGap):
                analyze("static", [self.save(rows)])

    def test_independence_and_integrity(self):
        a = self.save(static())
        with self.assertRaises(EvidenceGap):
            analyze("static", [a, a])
        for index, patch in [(0, dict(device_id="e"*32)), (0, dict(git="f"*40)),
                             (0, dict(config="e"*64)), (1, dict(faults=1)),
                             (1, dict(samples_dropped=1))]:
            rows = static(7000000)
            rows[index].update(patch)
            with self.subTest(patch=patch), self.assertRaises(EvidenceGap):
                analyze("static", [a, self.save(rows, "b")])
        for rows in (static(5000000), static(7000000, up=-3),
                     static(7000000)[:-1]):
            with self.assertRaises(EvidenceGap):
                analyze("static", [a, self.save(rows, "b")])

    def test_cli_never_replaces_result(self):
        path = self.save(static())
        out = self.folder / "result.json"
        tool = Path(__file__).with_name("imu_capture.py")
        args = [sys.executable, "-B", tool, "static", path, "--out", out]
        subprocess.run(args, check=True)
        body = out.read_bytes()
        self.assertEqual(json.loads(body)["status"], "candidate")
        second = subprocess.run(args, capture_output=True)
        self.assertNotEqual(second.returncode, 0)
        self.assertEqual(body, out.read_bytes())


if __name__ == "__main__":
    unittest.main()
