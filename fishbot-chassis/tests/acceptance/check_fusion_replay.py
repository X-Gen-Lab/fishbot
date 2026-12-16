"""Exercise the host C replay against FB1 protocol fixtures."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

from check_odometry import fb, frame, records, write
from fusion_replay import replay


class TestFusion(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.log = Path(tmp.name) / "records.jsonl"
        self.imu = Path(tmp.name) / "imu.json"
        self.header = next(records())
        stamp = {k: self.header[k] for k, _ in fb.PAYLOADS[1][1]}
        self.report = dict(
            status="candidate", mode="static", commissioned=False,
            identity=dict(stamp, imu_kind=2),
            candidate=dict(chip_up="-x", chip_bias_radps=[.01, 0, 0],
                           body_xyz_from_chip=None))

    def evaluate(self, rows):
        self.imu.write_text(json.dumps(self.report), encoding="utf-8")
        return replay(write(self.log, rows), self.imu, ENGINE, True)

    def test_no_imu(self):
        result = self.evaluate(records("turn"))
        self.assertEqual(result["fused_intervals"], 0)
        self.assertEqual(result["wheel"], result["fused"])
        self.assertAlmostEqual(result["wheel"]["yaw_deg"], 360, delta=.012)

    def test_time_and_sequence(self):
        rows = [self.header]
        stamps = [(0, 0xffffffff), (0, 0xffffffff), (1000, 0),
                  (1000, 1), (0, 2), (-50000, 3)]
        for i, (offset, seq) in enumerate(stamps):
            ts = (i + 1) * 50000
            rows.append(frame(
                2, 12+i, 1, ts+4000, release=ts, cycle=ts//10000,
                start=ts, end=ts+100, sample_us=ts+500, boot=3, state=1,
                raw_valid=15, valid=15, flags=55, imu_kind=2, imu_status=0,
                sensor_valid=1, imu_us=ts+100+offset, imu_seq=seq,
                gyro=(.03, 0., 0.)))
        result = self.evaluate(rows)
        self.assertEqual([p["imu_fused"] for p in result["trajectory"]],
                         [False, False, True, True, False])
        self.assertEqual(result["deferred_intervals"], 1)
        self.assertLess(result["fused"]["yaw_deg"], 0)

    def test_identity_and_mapping(self):
        self.report.update(mode="six")
        candidate = self.report["candidate"]
        candidate.update(body_xyz_from_chip=["+z", "+y", "-x"])
        self.evaluate(records())
        candidate.update(body_xyz_from_chip=["+y", "+z", "-x"])
        self.assertRaises(ValueError, self.evaluate, records())
        candidate.update(body_xyz_from_chip=["+z", "+y", "-x"])
        self.report["identity"]["git"] = "b" * 40
        self.assertRaises(ValueError, self.evaluate, records())


if __name__ == "__main__":
    ENGINE = Path(sys.argv.pop(1))
    unittest.main()
