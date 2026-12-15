"""Temporary synthetic records. No test result is hardware evidence."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

import evaluate


ROOT = Path(__file__).resolve().parent
ITEMS = ("H01", "H02", "H03a", "H03b", "H04", "H05", "H06",
         "H07", "H08", "H09", "H10", "H11")
DEVICE = dict(id="fixture-A", revision="v2", git="a" * 40,
              config_sha256="b" * 64, image_sha256="c" * 64)


def digest(value):
    data = json.dumps(value, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(data.encode()).hexdigest()


class HardwareTest(unittest.TestCase):
    def setUp(self):
        build = Path.cwd() if Path("CMakeCache.txt").is_file() else None
        temp = TemporaryDirectory(dir=build)
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.data = json.loads((ROOT / "template.json").read_bytes())
        self.data["device"] = DEVICE
        self.items = self.data["items"]

    def record(self, name, data):
        raw = data.encode()
        (self.folder / name).write_bytes(raw)
        return dict(path=name, sha256=hashlib.sha256(raw).hexdigest())

    def evaluate(self, key=None):
        manifest = self.folder / "manifest.json"
        manifest.write_text(json.dumps(self.data), encoding="utf-8")
        report = evaluate.evaluate(manifest)
        if key:
            return report["items"][key]
        self.assertEqual(report["qualification"], "NOT_ISSUED")
        return report

    def test_empty(self):
        self.data["device"] = None
        report = self.evaluate()
        self.assertEqual(tuple(report["items"]), ITEMS)
        self.assertEqual(report["status"], "NOT_RUN")
        for item in report["items"].values():
            self.assertEqual(item["status"], "NOT_RUN")
            for name in ("references", "cases", "criteria", "retest", "gaps"):
                self.assertTrue(item[name])

    def test_device_log_only(self):
        raw = self.record("device.log", "disabled=true\n")
        self.data["serial"] = [dict(capture_id="first", file=raw,
                                    items=["H02", "H10"])]
        report = self.evaluate()
        self.assertEqual(report["items"]["H02"]["status"], "INSUFFICIENT")
        self.assertEqual(report["items"]["H10"]["status"], "INSUFFICIENT")
        self.assertEqual(report["items"]["H01"]["status"], "NOT_RUN")
        self.assertEqual(report["serial"][0]["file"], raw)

    def bind(self, key):
        item = self.items[key]
        plan = dict(item=key, device=self.data["device"], plan=item["plan"])
        item["run"]["plan_sha256"] = digest(plan)
        item["review"]["run_sha256"] = digest(item["run"])

    def fixture(self, key="H02"):
        # Exercise the external-record branch within a temporary test only.
        early = key in ("H01", "H02", "H03a")
        plan = dict(
            operator="operator", reviewer="reviewer",
            frozen_at="2026-01-01T00:00:00Z", conditions="bench",
            load="load A", sync="common trigger", coverage="entire run",
            stop="test end or abort", trials=1 if early else 3,
            source=dict(kind="specification", version="fixture.1",
                        file=self.record("spec", "synthetic fixture")),
            references={}, limits={}, motion=None)
        if not early:
            plan["motion"] = dict(path="test fixture", envelope="bounded",
                                  timeout_ms=10000, link_loss="abort")
        run = dict(device=DEVICE, capture_id=key, source="external",
                   started_at=f"2026-01-0{2 if early else 4}T00:00:00Z",
                   ended_at=f"2026-01-0{2 if early else 4}T00:00:10Z",
                   deviations=[], raw={}, bench={}, aborted=False)
        review = dict(by="reviewer", decision="accepted",
                      reviewed_at=f"2026-01-0{3 if early else 5}T00:00:00Z",
                      note="synthetic fixture")
        spec = self.evaluate(key)
        for role in spec["references"]:
            plan["references"][role] = dict(
                instrument=role, source="external",
                valid_from="2025-01-01T00:00:00Z",
                valid_until="2026-02-01T00:00:00Z")
            run["raw"][role] = self.record(key + role, key + role)
        rows = ["case,trial,metric,value,unit"]
        for metric, rule in spec["criteria"].items():
            unit = rule["unit"]
            plan["limits"][metric] = dict(value="1", uncertainty="0",
                                           unit=unit)
            for case in spec["cases"]:
                for trial in range(1, plan["trials"] + 1):
                    rows.append(f"{case},{trial},{metric},1,{unit}")
        run["measurements"] = self.record(key + ".csv", "\n".join(rows))
        if key == "H07":
            plan["motion"]["timeout_ms"] = 100000
            run["ended_at"] = "2026-01-04T00:01:40Z"
            plan["t07"] = dict(targets_mps=["-1", "1"],
                               resolution_mps="0.001",
                               speed_uncertainty_mps="0")
            for num in (1, 2, 3, 4):
                run["bench"][f"M{num}"] = self.t07(num)
        if key == "H09":
            plan["t08"] = dict(distance_uncertainty_m="0",
                               yaw_uncertainty_deg="0")
            run["bench"]["T08"] = self.t08()
        item = dict(plan=plan, run=run, review=review)
        self.items[key] = item
        self.bind(key)
        return item

    def t07(self, num, start=200, speed=None, resolution="0.001"):
        measured = speed or f"1.00{num}"
        rows = ["target_mps,trial,t_s,measured_mps,resolution_mps"]
        for sign in ("-", ""):
            for trial in range(1, 4):
                for k in range(start, 400):
                    rows.append(f"{sign}1,{trial},{k/100:.2f},"
                                f"{sign}{measured},{resolution}")
        return self.record(f"M{num}.csv", "\n".join(rows))

    def t08(self, estimate="370", reference="360"):
        rows = ["mode,trial,external,wheel"]
        for n in range(1, 4):
            rows += [f"forward,{n},2,2.1", f"turn,{n},{reference},{estimate}",
                     f"lateral,{n},1,1.1"]
        return self.record("T08.csv", "\n".join(rows))

    def static_checks(self):
        for key in ("H01", "H02", "H03a"):
            self.fixture(key)

    def test_t07(self):
        self.static_checks()
        item = self.fixture("H07")
        self.assertEqual(self.evaluate("H07")["status"], "MEETS_CRITERIA")
        for options, status in (
            ({"start": 202}, "INSUFFICIENT"),  # first sample after 2.015 s
            ({"resolution": "0.1"}, "INSUFFICIENT"),
            ({"speed": "1.050001"}, "FAIL"),
            ({"speed": "1.050000"}, "MEETS_CRITERIA"),
        ):
            with self.subTest(options=options):
                item["run"]["bench"]["M2"] = self.t07(2, **options)
                self.bind("H07")
                self.assertEqual(self.evaluate("H07")["status"], status)
        item["plan"]["t07"]["speed_uncertainty_mps"] = "0.000001"
        self.bind("H07")
        self.assertEqual(self.evaluate("H07")["status"], "FAIL")
        del item["run"]["bench"]["M2"]
        self.bind("H07")
        self.assertEqual(self.evaluate("H07")["status"], "INSUFFICIENT")

    def test_t07_full_duration(self):
        self.static_checks()
        item = self.fixture("H07")
        # 4 individual wheels, two targets, three trials ending at 3.99 s.
        for duration, status in (
            (1, "INSUFFICIENT"), (95, "INSUFFICIENT"), (96, "MEETS_CRITERIA")
        ):
            with self.subTest(duration=duration):
                minutes, seconds = divmod(duration, 60)
                item["run"]["ended_at"] = (
                    f"2026-01-04T00:{minutes:02d}:{seconds:02d}Z")
                item["plan"]["motion"]["timeout_ms"] = duration * 1000
                self.bind("H07")
                result = self.evaluate("H07")
                self.assertEqual(result["status"], status)
                self.assertEqual(result["min_trial_time_s"], "95.76")
        # A sample outside the scoring window also occupies recording time.
        data = (self.folder / "M4.csv").read_text()
        data += "\n1,3,5.99,1.004,0.001"
        item["run"]["bench"]["M4"] = self.record("M4.csv", data)
        self.bind("H07")
        result = self.evaluate("H07")
        self.assertEqual(result["min_trial_time_s"], "97.76")
        self.assertEqual(result["status"], "INSUFFICIENT")

    def test_t08(self):
        self.static_checks()
        item = self.fixture("H09")
        self.assertEqual(self.evaluate("H09")["status"], "MEETS_CRITERIA")
        item["plan"]["t08"]["yaw_uncertainty_deg"] = "0.000001"
        self.bind("H09")
        self.assertEqual(self.evaluate("H09")["status"], "FAIL")
        item["plan"]["t08"]["yaw_uncertainty_deg"] = "0"
        for options, status in (
            ({"reference": "0"}, "INSUFFICIENT"),
            ({"estimate": "0"}, "FAIL"),
            ({"estimate": "370.001"}, "FAIL"),
        ):
            item["run"]["bench"]["T08"] = self.t08(**options)
            self.bind("H09")
            self.assertEqual(self.evaluate("H09")["status"], status)
        item["run"]["bench"]["T08"] = self.t08()
        item["plan"]["references"]["position"]["source"] = "wheel"
        self.bind("H09")
        self.assertEqual(self.evaluate("H09")["status"], "INSUFFICIENT")

    def test_all_items(self):
        for key in ITEMS:
            self.fixture(key)
        report = self.evaluate()
        self.assertEqual(report["status"], "EVIDENCE_COMPLETE")
        h09 = self.items["H09"]["run"]
        for entry in (h09["bench"]["T08"], h09["measurements"]):
            self.data["serial"] = [
                dict(capture_id="device-archive", file=entry, items=["H09"])]
            self.assertEqual(self.evaluate()["status"], "INSUFFICIENT")
            self.assertEqual(self.evaluate("H09")["status"], "INSUFFICIENT")
        self.data["serial"] = []
        item = self.items["H11"]
        item["plan"]["limits"]["min_heap"]["value"] = "2"
        self.bind("H11")
        self.assertEqual(self.evaluate()["status"], "FAIL")
        item["run"]["source"] = "synthetic"
        self.bind("H11")
        self.assertEqual(self.evaluate()["status"], "INSUFFICIENT")

    def test_non_independent_raw(self):
        item = self.fixture()
        raw = item["run"]["raw"]["current"]
        self.data["serial"] = [dict(capture_id="other", file=raw, items=[])]
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        self.data["serial"] = []
        item["run"]["raw"]["current"] = item["run"]["measurements"]
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        item["run"]["raw"]["current"] = raw
        self.data["serial"] = [dict(capture_id="source",
                                    file=item["plan"]["source"]["file"],
                                    items=[])]
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        self.data["serial"] = []
        item["plan"]["source"]["file"] = item["run"]["measurements"]
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")

    def test_unknown_identity(self):
        item = self.fixture()
        for value in ("0" * 32, "00:00:00:00:00:00", "unknown"):
            device = dict(DEVICE, id=value)
            self.data["device"] = item["run"]["device"] = device
            self.bind("H02")
            self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")

    def test_marked_source_reuse(self):
        original = self.fixture("H01")
        item = self.fixture("H02")
        for kind in ("mock", "sil", "qemu", "synthetic", "serial", "wheel"):
            source = original["run"]
            source["source"] = kind
            self.bind("H01")
            for file in (source["raw"]["bridge"], source["measurements"]):
                item["run"]["raw"]["bridge"] = file
                self.bind("H02")
                result = self.evaluate("H02")["status"]
                self.assertEqual(result, "INSUFFICIENT")
        original["run"]["source"] = "external"
        original["plan"]["references"]["bridge"]["source"] = "mock"
        item["run"]["raw"]["bridge"] = original["run"]["measurements"]
        self.bind("H01")
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")

    def test_boolean_criteria(self):
        item = self.fixture()
        metric = item["plan"]["limits"]["expected_current"]
        metric["value"] = "0"
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INVALID")
        metric["value"] = "1"
        rows = (self.folder / "H02.csv").read_text()
        rows = rows.replace("expected_current,1", "expected_current,0")
        item["run"]["measurements"] = self.record("H02.csv", rows)
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "FAIL")

    def test_off_boundary(self):
        item = self.fixture()
        self.assertEqual(self.evaluate("H02")["status"], "MEETS_CRITERIA")
        self.assertEqual(self.evaluate()["status"], "INSUFFICIENT")
        limit = item["plan"]["limits"]["current_delay"]
        limit["uncertainty"] = "0.000001"
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "FAIL")
        self.assertEqual(self.evaluate()["status"], "FAIL")
        item["review"]["decision"] = "rejected"
        self.assertEqual(self.evaluate("H02")["status"], "FAIL")

    def test_incomplete(self):
        original = self.fixture()
        for field, changes in (
            ("plan", dict(source=None)), ("run", dict(raw={})),
            ("plan", dict(reviewer="operator")),
            ("plan", dict(frozen_at="2026-01-02T00:00:00Z")),
            ("review", dict(by="operator")),
            ("review", dict(decision="pending")),
            ("review", dict(reviewed_at="2026-01-01T00:00:00Z")),
            ("run", dict(source="serial")), ("run", dict(source="synthetic")),
            ("run", dict(source="sil")), ("run", dict(source="mock")),
            ("run", dict(source="qemu")),
            ("run", dict(device=dict(DEVICE, id="other"))),
            ("run", dict(device=dict(DEVICE, revision="v3"))),
            ("run", dict(device=dict(DEVICE, git="d" * 40))),
            ("run", dict(deviations=["trigger lost"])),
        ):
            with self.subTest(changes=changes):
                item = self.items["H02"] = deepcopy(original)
                item[field].update(changes)
                self.bind("H02")
                self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")

    def test_threshold_and_reference(self):
        item = self.fixture()
        plan = item["plan"]
        first = next(iter(plan["references"].values()))
        first["valid_until"] = item["run"]["ended_at"]
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        first["valid_until"] = "2026-01-03T00:00:00Z"
        first["source"] = "wheel"
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        first["source"] = "external"
        plan["limits"]["current_delay"]["value"] = None
        self.bind("H02")
        report = self.evaluate("H02")
        self.assertEqual(report["status"], "INSUFFICIENT")
        pending = [r for r in report["results"] if r["within_limit"] is None]
        self.assertEqual([r["metric"] for r in pending], ["current_delay"] * 4)
        plan["limits"]["current_delay"]["value"] = "2"
        self.assertEqual(self.evaluate("H02")["status"], "INVALID")
        self.bind("H02")
        item["run"]["capture_id"] = "edited"
        self.assertEqual(self.evaluate("H02")["status"], "INVALID")

    def test_evidence_integrity(self):
        item = self.fixture()
        record = next(iter(item["run"]["raw"].values()))
        path = self.folder / record["path"]
        path.write_bytes(b"replaced")
        self.assertEqual(self.evaluate("H02")["status"], "INVALID")
        path.unlink()
        self.assertEqual(self.evaluate("H02")["status"], "INSUFFICIENT")
        record["path"] = "../external.bin"
        self.bind("H02")
        self.assertEqual(self.evaluate("H02")["status"], "INVALID")

    def test_validated_csv(self):
        item = self.fixture()
        rows = (self.folder / "H02.csv").read_text().splitlines()
        for contents, status in (
            (rows[:-1], "INSUFFICIENT"),
            (rows + [rows[1]], "INVALID"),
            ([r.replace(",1,us", ",NaN,us") for r in rows], "INVALID"),
            ([r.replace(",1,us", ",1,ms") for r in rows], "INVALID"),
        ):
            item["run"]["measurements"] = self.record(
                "H02.csv", "\n".join(contents))
            self.bind("H02")
            self.assertEqual(self.evaluate("H02")["status"], status)

    def test_motion_prerequisites(self):
        self.fixture("H03b")
        self.assertEqual(self.evaluate("H03b")["status"], "INSUFFICIENT")
        self.static_checks()
        self.assertEqual(self.evaluate("H03b")["status"], "MEETS_CRITERIA")
        self.items["H03b"]["plan"]["motion"]["timeout_ms"] = 9999
        self.bind("H03b")
        self.assertEqual(self.evaluate("H03b")["status"], "INSUFFICIENT")
        self.items["H03b"]["plan"]["motion"]["timeout_ms"] = 10000
        self.bind("H03b")
        self.items["H03a"]["review"]["reviewed_at"] = "2026-01-04T00:00:00Z"
        self.assertEqual(self.evaluate("H03b")["status"], "INSUFFICIENT")
        self.items["H03a"]["review"]["reviewed_at"] = "2026-01-03T00:00:00Z"
        self.items["H03b"]["plan"]["motion"] = None
        self.bind("H03b")
        self.assertEqual(self.evaluate("H03b")["status"], "INSUFFICIENT")

    def test_cli_invalid(self):
        for data in ('{"x":0, "x":1}', '{"x":NaN}',
                     json.dumps(dict(self.data, commissioned=True))):
            path = self.folder / "manifest.json"
            path.write_text(data, encoding="utf-8")
            run = subprocess.run(
                [sys.executable, "-B", ROOT / "evaluate.py", path],
                capture_output=True, check=False)
            self.assertEqual(run.returncode, 2)
            self.assertEqual(json.loads(run.stdout)["status"], "INVALID")

    def test_cli_out(self):
        path = self.folder / "report.json"
        command = [sys.executable, "-B", ROOT / "evaluate.py",
                   ROOT / "template.json", "--out", path]
        run = subprocess.run(command, capture_output=True, check=False)
        self.assertEqual(run.returncode, 1)
        report = json.loads(path.read_bytes())
        self.assertEqual(report["status"], "NOT_RUN")
        retry = subprocess.run(command, capture_output=True, check=False)
        self.assertEqual(retry.returncode, 2)


if __name__ == "__main__":
    unittest.main()
