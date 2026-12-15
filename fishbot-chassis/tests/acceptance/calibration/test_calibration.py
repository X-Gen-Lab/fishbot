"""WP05 independent synthetic fixture and negative tests. Never access UART."""

import hashlib
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from jsonschema import Draft7Validator

from calibrate import template
from evidence import EvidenceGap, assess, decode, digest, utc
from telemetry_source import (
    inspect_archive, status_of, verify_device, verify_window
)
from tools.telemetry import archive

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tests/acceptance/telemetry"))
from check_vectors import vectors


NOW = utc("2026-02-01T00:00:00Z")
LIMITS = {
    "encoder": {"counts_per_turn_error": 1, "distance_error_m": 0.001},
    "imu": {"accel_error_mps2": 0.01, "gyro_error_radps": 0.002,
            "noise_radps": 0.002, "drift_radps": 0.002},
    "voltage": {"error_v": 0.005},
    "sonar": {"error_mm": 1},
}
UNCERTAINTY = {
    "encoder": {"turns": 0.0001, "distance_m": 0.0001},
    "imu": {"accel_mps2": 0.001, "gyro_radps": 0.0001},
    "voltage": {"reference_v": 0.002},
    "sonar": {"reference_mm": 0.5}
}


def stamp(day):
    return f"2026-01-{day:02d}T00:00:00Z"


def pairs(kind, fit):
    if kind == "encoder":
        for i, wheel in enumerate(("RR", "RL", "FL", "FR")):
            for turns in ((1, -2) if fit else (-1, 3)):
                ticks = 1980 * turns * (-1 if i % 2 else 1)
                yield dict(socket=f"M{i + 1}", wheel=wheel,
                           start_count=4294967290,
                           end_count=(4294967290 + ticks) % 2**32, turns=turns,
                           distance_m=turns * 0.15)
    elif kind == "imu":
        for i, orientation in enumerate(("+x", "-x", "+y", "-y", "+z", "-z")):
            values = [0, 0, 0]
            values[(1, 0, 2)[i // 2]] = (1, -1, -1, 1, 1, -1)[i] * 9.8
            for bias in (0.009, 0.011):
                yield dict(window=str(i), pose=orientation, gravity_mps2=9.8,
                           accel_mps2=values, gyro_radps=[bias, -0.02, 0.03])
    else:
        for x in ((500, 1000, 1500) if fit else (600, 900, 1200)):
            if kind == "voltage":
                yield dict(pin_mv=x, reference_v=0.004 * x + 0.1)
            else:
                yield dict(echo_us=x, reference_mm=0.17 * x + 2)
        if kind == "sonar":
            yield dict(status="no_echo")
            yield dict(status="saturated")


def write(path, value):
    raw = json.dumps(value, sort_keys=True, indent=2).encode() + b"\n"
    path.write_bytes(raw)
    return hashlib.sha256(raw).hexdigest()


class Trial:
    """Controlled, externally labeled series. Not real-device evidence."""

    def __init__(self, folder, kind):
        self.folder = folder
        self.package = {"version": 1, "revisions": []}
        self.scope = dict(kind=kind, source="synthetic", device="fixture-a",
                          hardware="board-v2", component="sensor-7",
                          condition="level-bench-20C", git="a" * 40,
                          config_sha256="b" * 64)
        self.append()

    def append(self):
        kind = self.scope["kind"]
        history = self.package["revisions"]
        n = len(history)
        self.plan = dict(
            scope=self.scope.copy(), frozen_at=stamp(1 + n * 6),
            valid_until="2026-03-01T00:00:00Z", operator="fixture-runner",
            algorithm="fishbot-v1", outliers="retain_all",
            previous_sha256=digest(history[-1]) if history else None,
            fit=f"fit-{n}", holdout=f"holdout-{n}", max_sync_us=2,
            min_valid=3, limit_source="synthetic-fixture-v1",
            limits=dict(LIMITS[kind], invalid_fraction=0.4))
        self.revision = dict(plan=self.plan, review=None, revocation=None)
        history.append(self.revision)
        self.batches = {}
        for j, part in enumerate(("fit", "holdout")):
            samples = []
            for i, row in enumerate(pairs(kind, j == 0)):
                t = 1000000 * (1 + j + n * 2) + i * 50000
                if kind == "encoder":
                    row["start_us"] = t - 40000
                    row["ref_start_us"] = t - 40010
                samples.append({"t_us": t, "ref_us": t - 10,
                                "status": "ok", **row})
            self.batches[part] = dict(
                version=1, capture_id=self.plan[part], scope=self.scope.copy(),
                captured_at=stamp(2 + n * 6 + j), operator="fixture-runner",
                plan_sha256=digest(self.plan), samples=samples,
                clock=dict(method="pulse", offset_us=10, uncertainty_us=2),
                instrument=dict(id="fixture-b", source="synthetic",
                                calibrated_at=stamp(1),
                                valid_until="2026-04-01T00:00:00Z",
                                uncertainty=UNCERTAINTY[kind].copy()))

    def materialize(self):
        for part, batch in self.batches.items():
            path = self.folder / ("capture-" + self.plan[part] + ".json")
            self.revision[part + "_sha256"] = write(path, batch)
        write(self.folder / "package.json", self.package)

    def check(self):
        self.materialize()
        return assess(self.folder, NOW)

    def review(self, day=4):
        proof = self.check()
        self.revision["review"] = dict(
            candidate_sha256=proof["candidate_sha256"],
            reviewer="fixture-reviewer", at=stamp(day),
            decision="accept", notes="simulation only")
        return self.check()

    def revoke(self, day=5):
        self.revision["revocation"] = dict(
            review_sha256=digest(self.revision["review"]), at=stamp(day),
            by="fixture-reviewer", reason="part replaced",
            impact="fixture-a sensor-7")
        return self.check()


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)

    def test_schema_and_templates(self):
        schema = Path(__file__).with_name("evidence.v1.schema.json")
        Draft7Validator.check_schema(decode(schema.read_bytes()))
        for kind in LIMITS:
            forms = template(kind)
            case = Trial(self.folder, kind)
            case.materialize()
            self.assertEqual(set(forms["sample"]),
                             set(case.batches["fit"]["samples"][0]))
            self.assertEqual(set(forms["package"]["revisions"][0]),
                             set(case.revision))
            self.assertEqual(forms["capture"]["samples"], [])
        for bad in ('{"x":1,"x":2}', 'NaN', '1e1000', '-Infinity'):
            with self.assertRaises(ValueError):
                decode(bad)

    def test_encoder(self):
        result = Trial(self.folder, "encoder").check()
        self.assertEqual(result["status"], "reviewable")
        model = result["candidate"]["fit"]["parameters"]
        for i, wheel in enumerate(("RR", "RL", "FL", "FR")):
            p = model[f"M{i + 1}"]
            self.assertEqual(p["wheel"], wheel)
            self.assertEqual(p["counts_per_turn"], 1980)
            self.assertAlmostEqual(p["m_per_count"], 0.15 / 1980)
            self.assertEqual(p["sign"], (-1) ** i)

    def test_encoder_individual_nominal_error(self):
        case = Trial(self.folder, "encoder")
        case.plan["limits"]["counts_per_turn_error"] = 1.5
        for batch in case.batches.values():
            batch["plan_sha256"] = digest(case.plan)
        first, reverse = case.batches["fit"]["samples"][:2]
        first["end_count"] += 2
        reverse["end_count"] -= 1
        proof = case.review()
        self.assertEqual(proof["status"], "metrics_failed")
        batch = proof["candidate"]["fit"]
        self.assertAlmostEqual(batch["parameters"]["M1"]["counts_per_turn"],
                               1980.8)
        self.assertEqual(batch["maxima"]["counts_per_turn_error"], 2)

    def test_orientation_noise_and_bandwidth(self):
        result = Trial(self.folder, "imu").check()
        self.assertEqual(result["status"], "reviewable")
        batch = result["candidate"]["holdout"]
        model = batch["parameters"]
        self.assertEqual(model["body_xyz_from_chip"], ["+y", "-x", "+z"])
        self.assertEqual(model["chip_bias_radps"], [0.01, -0.02, 0.03])
        self.assertEqual(batch["windows"][1]["sampling_limit_hz"], 10)
        self.assertAlmostEqual(batch["maxima"]["noise_radps"], 0.001 * 2**0.5)

    def test_voltage_and_sonar(self):
        for kind, gain, offset in (("voltage", 0.004, 0.1),
                                   ("sonar", 0.17, 2)):
            case = Trial(self.folder, kind)
            result = case.check()
            self.assertEqual(result["status"], "reviewable")
            batch = result["candidate"]["holdout"]
            self.assertAlmostEqual(batch["parameters"]["gain"], gain)
            self.assertAlmostEqual(batch["parameters"]["offset"], offset)
            self.assertEqual(len(batch["residuals"]), 3)
            if kind == "sonar":
                self.assertEqual(batch["status"]["no_echo"], 1)
                self.assertEqual(batch["status"]["saturated"], 1)
        case.batches["holdout"]["samples"][1]["reference_mm"] = 75
        failed = case.check()
        self.assertEqual(failed["status"], "metrics_failed")
        self.assertEqual(failed["candidate"]["failures"], ["holdout.error_mm"])
        self.assertEqual(batch["parameters"],
                         failed["candidate"]["fit"]["parameters"])

    def test_sonar_reasons(self):
        for reason, expected in ((2, "no_echo"), (3, "no_echo"),
                                 (4, "multiple"), (5, "saturated"),
                                 (6, "out_of_range")):
            row = dict(echo_reason=reason, quality="",
                       _status="no_echo" if reason < 6 else "out_of_range")
            self.assertEqual(status_of("sonar", row), expected)

    def test_revisions_revoke_and_rollback(self):
        case = Trial(self.folder, "voltage")
        self.assertEqual(case.review()["status"], "reviewed")
        revoked = case.revoke()
        self.assertEqual(revoked["status"], "revoked")
        saved = (self.folder / "package.json").read_bytes()
        case.append()
        newest = case.review(day=10)
        self.assertEqual(newest["status"], "reviewed")
        self.assertEqual(newest["history"][0]["status"], "revoked")
        self.assertEqual(newest["history"][0]["superseded_by"],
                         newest["revision_sha256"])
        self.assertEqual(newest, assess(self.folder, NOW))
        self.assertEqual(assess(self.folder, utc("2026-03-01T00:00:00Z"))
                         ["status"], "expired")
        (self.folder / "package.json").write_bytes(saved)
        with self.assertRaises(EvidenceGap):
            assess(self.folder, NOW, expected=newest["revision_sha256"])
        case.plan["previous_sha256"] = "0" * 64
        with self.assertRaisesRegex(EvidenceGap, "chain"):
            case.check()

    def test_changed_application_or_measurement(self):
        case = Trial(self.folder, "voltage")
        case.check()
        for key in ("device", "component", "condition", "hardware"):
            with self.assertRaisesRegex(EvidenceGap, "scope"):
                assess(self.folder, NOW, {**case.scope, key: "replacement"})
        path = self.folder / "capture-fit-0.json"
        path.write_bytes(path.read_bytes() + b" ")
        with self.assertRaisesRegex(EvidenceGap, "SHA-256"):
            assess(self.folder, NOW)
        case.plan["limits"]["error_v"] = 0.8
        with self.assertRaisesRegex(EvidenceGap, "frozen"):
            case.check()

    def test_reviewer(self):
        case = Trial(self.folder, "voltage")
        case.review()
        review = case.revision["review"]
        review["decision"] = "reject"
        self.assertEqual(case.check()["status"], "rejected")
        review["reviewer"] = "  FIXTURE-RUNNER "
        with self.assertRaisesRegex(EvidenceGap, "self"):
            case.check()
        review["reviewer"] = "other"
        case.batches["fit"]["samples"][0]["reference_v"] = 1.5
        with self.assertRaisesRegex(EvidenceGap, "candidate digest"):
            case.check()

    def test_independent_sources(self):
        for key, value in (("id", "fixture-a"), ("source", "onboard"),
                           ("valid_until", stamp(3)), ("uncertainty", {})):
            case = Trial(self.folder, "voltage")
            case.batches["holdout"]["instrument"][key] = value
            with self.assertRaises(EvidenceGap):
                case.check()
        for source in ("synthetic", "mock", "sil", "qemu"):
            case = Trial(self.folder, "voltage")
            case.plan["scope"]["source"] = source
            for batch in case.batches.values():
                batch["scope"]["source"] = source
                batch["plan_sha256"] = digest(case.plan)
            self.assertEqual(case.check()["status"], "reviewable")
            with self.assertRaisesRegex(EvidenceGap, "scope"):
                assess(self.folder, NOW, {**case.scope, "source": "device"})
        case = Trial(self.folder, "voltage")
        case.plan["scope"]["source"] = "device"
        for batch in case.batches.values():
            batch["scope"]["source"] = "device"
            batch["instrument"]["source"] = "external"
            batch["plan_sha256"] = digest(case.plan)
        with self.assertRaisesRegex(EvidenceGap, "archive"):
            case.check()

    def test_malformed_or_inadequate(self):
        for kind, key, value in (("encoder", "wheel", "FR"),
                                 ("encoder", "end_count", 2**31 - 6),
                                 ("encoder", "ref_start_us", 1),
                                 ("imu", "pose", None),
                                 ("voltage", "ref_us", 1),
                                 ("sonar", "t_us", 1)):
            case = Trial(self.folder, kind)
            case.batches["fit"]["samples"][0][key] = value
            with self.assertRaises(EvidenceGap):
                case.check()
        for key in ("ticks_multiplier", "commissioned", "model"):
            case = Trial(self.folder, "encoder")
            case.plan[key] = 4
            with self.assertRaises(ValueError):
                case.check()
        case = Trial(self.folder, "sonar")
        case.batches["fit"]["samples"] = case.batches["fit"]["samples"][:1]
        with self.assertRaises(EvidenceGap):
            case.check()
        for key, value in (("fit", "holdout-0"), ("limit_source", None),
                           ("limits", {})):
            case = Trial(self.folder, "imu")
            case.plan[key] = value
            with self.assertRaises(EvidenceGap):
                case.check()

    def test_batch_independence(self):
        case = Trial(self.folder, "encoder")
        case.batches["holdout"]["samples"] = case.batches["fit"]["samples"]
        with self.assertRaisesRegex(EvidenceGap, "reused"):
            case.check()
        case = Trial(self.folder, "encoder")
        case.batches["holdout"]["captured_at"] = stamp(2)
        with self.assertRaisesRegex(EvidenceGap, "overlapping"):
            case.check()
        case = Trial(self.folder, "encoder")
        for batch in case.batches.values():
            for row in batch["samples"]:
                row["turns"] /= 4
        self.assertEqual(case.check()["status"], "metrics_failed")

    def test_preliminary_archive(self):
        for name in archive.REQUIRED:
            (self.folder / name).write_bytes(b"")
        write(self.folder / "metrics.json", {"segments": [
            {"segment": 0, "battery": {"pin_mv": {"valid": 2}}}
        ]})
        archive.finish(self.folder, dict(
            schema=1, complete=False, reasons=["no_identity"], source="file",
            capture_id="fixture", segments=[{"segment": 0, "identity": None}]))
        report = inspect_archive(self.folder)
        self.assertEqual(report["status"], "evidence_insufficient")
        status = report["segments"][0]["candidates"]
        self.assertEqual(status["voltage"]["observations"]["pin_mv"]["valid"],
                         2)
        self.assertIsNone(status["encoder"]["observations"]["m2_count"])
        (self.folder / "raw.bin").write_bytes(b"changed")
        with self.assertRaises(ValueError):
            inspect_archive(self.folder)

    def test_omitted_and_changed_rows(self):
        samples = [{"t_us": t, "status": "ok"} for t in (100, 300)]
        rows = [dict(source_us=t, _status="ok", quality="", gap=0,
                     pin_mv=t) for t in (100, 200, 300)]
        for reason in ("ok", "bus_error"):
            rows[1]["_status"] = reason
            with self.assertRaisesRegex(EvidenceGap, "window mismatch"):
                verify_window("voltage", samples, rows, 100, 300)
        samples.insert(1, dict(t_us=200, status="missing"))
        verify_window("voltage", samples, rows, 100, 300)
        rows[1]["gap"] = 1
        with self.assertRaisesRegex(EvidenceGap, "gap"):
            verify_window("voltage", samples, rows, 100, 300)

    def test_golden_capture_and_device_binding(self):
        original = [p.read_bytes() for p in sorted((ROOT / "config").glob(
            "*.json"))]
        frames = list(vectors())[:3]
        raw = self.folder / "wire.bin"
        raw.write_bytes(b"".join(line + b"\n" for line, _ in frames))
        folder = self.folder / "telemetry" / "example"
        subprocess.run([sys.executable, "-B", "-m", "tools.telemetry",
                        "capture", "--input", str(raw), "--origin",
                        "synthetic", "--out", str(folder)],
                       cwd=ROOT, check=True, capture_output=True)
        report = inspect_archive(folder)
        self.assertEqual(report["origin"], "synthetic")
        self.assertEqual(report["status"], "evidence_insufficient")
        obs = report["segments"][0]["candidates"]
        self.assertEqual(obs["imu"]["observations"]["gyro_radps_x"]["valid"],
                         1)
        pin = obs["voltage"]["observations"]["pin_mv"]
        self.assertEqual(pin["min"], 2341)
        sample = dict(status="ok", t_us=1900000, pin_mv=2341)
        info = frames[0][1]
        scope = dict(kind="voltage", device=info["device_id"], git=info["git"],
                     config_sha256=info["config"])
        link = dict(manifest_sha256=report["manifest_sha256"], segment=0)
        capture = dict(telemetry=link, samples=[sample], scope=scope,
                       captured_at=stamp(2))
        frozen = utc(stamp(1))
        with self.assertRaisesRegex(EvidenceGap, "serial"):
            verify_device(self.folder, "example", capture, set(), frozen)
        # Simulate only a serial adapter's metadata in this temporary fixture.
        manifest = folder / "manifest.json"
        data = decode(manifest.read_bytes())
        data.update(source="serial", origin="unknown",
                    started_at="2026-01-02T00:00:00+00:00",
                    finished_at="2026-01-02T00:01:00+00:00")
        link["manifest_sha256"] = write(manifest, data)
        verify_device(self.folder, "example", capture, set(), frozen)
        with self.assertRaisesRegex(EvidenceGap, "capture date"):
            verify_device(self.folder, "example", capture, set(), utc(stamp(2)))
        with self.assertRaisesRegex(EvidenceGap, "same boot"):
            previous = {("boot", info["boot_id"], sample["t_us"])}
            verify_device(self.folder, "example", capture, previous, frozen)
        sample["t_us"] += 60000001
        capture["samples"].insert(0, dict(t_us=1900000, status="ok"))
        with self.assertRaisesRegex(EvidenceGap, "capture date"):
            verify_device(self.folder, "example", capture, set(), frozen)
        capture["samples"].pop(0)
        sample["t_us"] = 1900000
        sample["pin_mv"] = 2342
        with self.assertRaisesRegex(EvidenceGap, "ADC"):
            verify_device(self.folder, "example", capture, set(), frozen)
        self.assertEqual(original, [
            p.read_bytes() for p in sorted((ROOT / "config").glob("*.json"))])


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "--demo":
        out = Path(sys.argv[3])
        out.mkdir(parents=True, exist_ok=False)
        demo = Trial(out, sys.argv[2])
        demo.review()
        demo.revoke()
        demo.append()
        demo.review(day=10)
    else:
        unittest.main()
