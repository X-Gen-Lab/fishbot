"""Offline direction, integrity and zero-wheel regressions. No serial I/O."""
import json
from pathlib import Path
import tempfile
import unittest

import motion_matrix as matrix


def fixture(command):
    """Exact increments including uint32 wrap and a crossed STOP/RUN."""
    config, digest = matrix.profile()
    cal = config["calibration"]
    rows = []
    frame = 0
    cycle = 0

    def emit(kind, **fields):
        nonlocal frame
        frame += 1
        rows.append(dict(kind=kind, boot_id=42, segment=0, frame_seq=frame,
                         tx_us=100 + frame * 50000, frame_gap=0, quality=[],
                         **fields))

    def op(code):
        goal = command if code == 2 else [0, 0, 0]
        rows.append(dict(op=code, goal=goal, cycle=cycle))

    commit = "e" * 40
    emit("identity", git=commit, device_id="f"*32, board="4WD V2", mode=1,
         period_us=10000, config=digest)

    def health():
        emit("health", missed=0, overrun=0, timing_faults=0, faults=0,
             off_failures=0, driver_off_failures=0, samples_dropped=0,
             events_dropped=89)

    health()
    x, y, yaw = command
    # Independent sign patterns in M1..M4 order.
    targets = [x + y * lat + yaw * .1965 * turn
               for lat, turn in [(-1, -1), (1, 1), (1, -1), (-1, 1)]]
    ticks = [0 if not t else (-100 if t * s < 0 else 100)
             for t, s in zip(targets, cal["motor_sign"])]

    def counts(n):
        return [round(v * n * .05 / .076159) for v in targets]

    def sample(state, n, permitted=False):
        nonlocal cycle
        cycle += 5
        run = state == 3
        raw = [(4 + c * s) % 2**32 for c, s in
               zip(counts(n), cal["encoder_sign"])]
        emit("sample", cycle=cycle, end=cycle * 10000, state=state, boot=3,
             raw_valid=15, valid=15, raw_counts=raw,
             reason=int(state in (1, 4)),
             write_mask=15 if run else 0, disabled=not run, permitted=permitted,
             applied_ticks=ticks.copy() if run else [0]*4,
             fresh=True, commit_valid=True, odom_valid=True,
             off_failed=False, timing_failed=False, write_failed_mask=0,
             off_failed_mask=0)

    sample(1, 0)
    op(1)
    sample(2, 0, True)
    op(2)
    for n in range(61):
        if n in (30, 59):
            health()
        sample(3, n, True)
        op(2)
    op(3)
    sample(3, 61)
    sample(4, 61)
    sample(1, 61)
    result = dict(command=command, commit=commit, requested_ms=3050,
                  peaks=list(map(abs, ticks)), change=counts(61), error="",
                  run_samples=62, last=[1, 1, True, [0]*4])
    return rows, result


class TestMatrix(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def save(self, rows, result, name="capture"):
        trial = self.root / name
        trial.mkdir(exist_ok=True)
        (trial / "result.json").write_text(json.dumps(result), encoding="utf-8")
        (trial / "wire.jsonl").write_text(
            "".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
        return trial

    def test_all_directions_and_partial_matrix(self):
        paths = [self.save(*fixture(list(cmd)), name)
                 for cmd, name in matrix.DIRECTIONS.items()]
        report = matrix.evaluate(paths)
        self.assertTrue(report["complete"] and report["meets_goals"])
        self.assertFalse(report["hardware_accepted"])
        self.assertEqual(len(report["runs"]), 10)
        subset = matrix.evaluate([self.root / "forward_left"])
        self.assertFalse(subset["complete"])
        self.assertEqual(len(subset["missing"]), 9)
        wheels = subset["runs"][0]["wheels"]
        self.assertEqual([w["target_mm_s"] for w in wheels], [0, 28, 28, 0])
        self.assertEqual(wheels[1]["window_count"], 36)
        self.assertEqual(wheels[0]["travel_counts"], 0)
        self.assertFalse(wheels[3]["peak_ticks"])

    def test_inactive_wheel_excursion_and_output(self):
        rows, result = fixture([14, -14, 0])
        run = [s for s in rows if s.get("state") == 3]
        run[0]["raw_counts"][1] += 1
        run[-1]["applied_ticks"][2] = 1
        result["peaks"][2] = 1
        report = matrix.evaluate([self.save(rows, result)])
        self.assertFalse(report["meets_goals"])
        wheels = report["runs"][0]["wheels"]
        self.assertIn("idle_wheel_motion", wheels[1]["issues"])
        self.assertEqual(wheels[1]["net_counts"], 0)
        self.assertEqual(wheels[1]["peak_abs_counts"], 1)
        self.assertEqual(wheels[1]["travel_counts"], 2)
        self.assertIn("nonzero_output", wheels[2]["issues"])

    def test_reverse_wrong_output_and_single_window_pause(self):
        rows, result = fixture([-20, 0, 0])
        run = [s for s in rows if s.get("state") == 3]
        run[0]["applied_ticks"][0] *= -1
        for r in [s for s in rows if s.get("kind") == "sample"]:
            r["raw_counts"][1] = (8 - r["raw_counts"][1]) % 2**32
        result["change"][1] *= -1
        for r in run[21:26]:
            r["raw_counts"][2] = run[20]["raw_counts"][2]
        report = matrix.evaluate([self.save(rows, result)])
        self.assertFalse(report["meets_goals"])
        wheels = report["runs"][0]["wheels"]
        self.assertIn("output_direction", wheels[0]["issues"])
        self.assertIn("encoder_direction", wheels[1]["issues"])
        self.assertEqual(wheels[2]["nonpositive_windows"], 1)
        self.assertIn("pause", wheels[2]["issues"])

    def test_integrity(self):
        for index, changes in [
                (0, dict(config="0" * 64)), (1, dict(faults=1)),
                (2, dict(raw_counts=[0, 0, 0, 2**32])), (3, dict(op=2)),
                (4, dict(boot_id=10)), (5, dict(goal=[-20, 0, 0])),
                (6, dict(permitted=False)), (6, dict(write_mask=7)),
                (8, dict(frame_seq=42)), (8, dict(end=20000000)),
                (-4, dict(op=2)), (-2, dict(applied_ticks=[0, 0, 0, 1])),
                (-1, dict(disabled=False)), (-1, dict(state=4))]:
            rows, result = fixture([20, 0, 0])
            rows[index].update(changes)
            with self.subTest(index=index, changes=changes):
                with self.assertRaises(ValueError):
                    matrix.evaluate([self.save(rows, result)])

    def test_device_mix_and_reuse(self):
        one = self.save(*fixture([20, 0, 0]), "one")
        rows, result = fixture([0, 20, 0])
        rows[0]["device_id"] = "a" * 32
        two = self.save(rows, result, "two")
        with self.assertRaisesRegex(ValueError, "devices"):
            matrix.evaluate([one, two])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            matrix.evaluate([one, one])

    def test_missing_renewal_and_mismatched_peaks(self):
        rows, result = fixture([0, 0, -102])
        del rows[7]
        with self.assertRaisesRegex(ValueError, "renewal"):
            matrix.evaluate([self.save(rows, result)])
        rows, result = fixture([0, 0, 102])
        result["peaks"][0] += 1
        with self.assertRaisesRegex(ValueError, "summary"):
            matrix.evaluate([self.save(rows, result)])

    def test_historical_and_new_event_losses(self):
        rows, result = fixture([20, 0, 0])
        health = [r for r in rows if r.get("kind") == "health"]
        base = matrix.evaluate([self.save(rows, result)])
        self.assertTrue(base["meets_goals"])
        self.assertEqual(base["events_dropped"]["capture"]["initial"], 89)
        self.assertEqual(base["events_dropped"]["capture"]["added"], 0)
        health[-1]["events_dropped"] = 91
        changed = matrix.evaluate([self.save(rows, result)])
        self.assertFalse(changed["meets_goals"])
        self.assertEqual(changed["events_dropped"]["capture"]["final"], 91)
        self.assertEqual(changed["runs"][0]["events_dropped"]["added"], 2)
        for invalid in (88, 92, True, 2**32):
            health[1]["events_dropped"] = invalid
            with self.assertRaisesRegex(ValueError, "events_dropped"):
                matrix.evaluate([self.save(rows, result)])
        for r in health:
            r["events_dropped"] = 2**32 - 1
        saturated = matrix.evaluate([self.save(rows, result)])
        self.assertFalse(saturated["meets_goals"])


if __name__ == "__main__":
    unittest.main()
