"""Exercise the serial acceptance boundary without opening a device."""
import contextlib
import hashlib
import io
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

from check_vectors import FORMATS, envelope

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.telemetry import capture
from tools.telemetry.__main__ import main as telemetry
from tools.telemetry.archive import digest, write_json


DEVICE = bytes(range(16))
COMMIT = "a" * 40
ROOT = Path(__file__).resolve().parents[3]
PROFILES = {k: json.loads((ROOT / "config" / (k + ".json")).read_bytes())
            for k in ("board", "chassis", "calibration")}
CONFIG = hashlib.sha256(json.dumps(PROFILES, sort_keys=True,
                                  separators=(",", ":")).encode()).hexdigest()
BIN = b"synthetic test image"
SHA = hashlib.sha256(BIN).hexdigest()
PORT = dict(port="virtual", usb=None, serial_number=None, location=None)


def wire(mode=0, permitted_at=None):
    """Generate a nominal minute for the acceptance checker only."""
    seq = 0
    for i in range(1200):
        cycle, tx = 500 + 5 * i, 5000000 + 50000 * i
        start = tx - 3000
        slow = tx - i % 2 * 50000 - 12000
        if i % 20 == 0:
            seq += 1
            data = struct.pack(FORMATS[0], DEVICE, COMMIT.encode(),
                               CONFIG.encode(), b"1.1.0", b"v6.1.1", b"4WD V2",
                               10000, mode, 0)
            yield envelope(1, data, seq, tx - 100)
        if i % 20 == 6:
            seq += 1
            data = struct.pack(FORMATS[2], cycle, 0, 754, cycle,
                               500, 600, 700, 0, 100, 100, 500, 100, 100,
                               0, 0, 0, 0, 0, 0, 4, 4096, 2345, 1234,
                               100000, 85000, *([0] * 17))
            yield envelope(3, data, seq, tx - 100)
        seq += 1
        flags = 55 | (0x200 if i == permitted_at else 0)
        data = struct.pack(
            FORMATS[1], cycle, start, start + 10, start + 20, start + 500,
            start + 20, 10, 20, 30, 40, 0, 0, 0, 0, 40, 1, 15, 15, 3, 1, 0,
            flags, *([0] * 9), tx - 5000, slow, slow, cycle, i // 2 + 1,
            i // 2 + 1, 0, 0, 16384, 0, 0, 0, 1234, 2300, 4000, 0, 0,
            9.80665, 0, 0, 0, .686, 11.546, 11.546, 31, 1, 0, 0, 0, 1, 0)
        yield envelope(2, data, seq, tx)


def damaged(stream):
    """Modify fields in independently CRC-valid lines, leaving no gaps."""
    import base64

    changes = {
        3: (84, "<B", 13),       # M2 missing
        7: (89, "<H", 0x237),    # permission
        8: (76, "<I", 1),        # lost diagnostic sample in health
        9: (200, "<B", 30),      # missing IMU
        10: (160, "<I", 3000),   # echo and range disagree
        11: (104, "<Q", 0),      # no IMU timestamp
        12: (4, "<Q", 100),      # release grid
        13: (89, "<H", 63),     # unknown mounting but claims fusion
        14: (128, "<I", 550),   # reuse previous IMU ID with newer stamp
        15: (196, "<f", -100.), # impossible filtered voltage
        17: (196, "<f", 10.),   # unsupported voltage step
        30: (92, "<I", 0),       # diagnostic stack missing in health
        52: (0, "<I", 650),      # health rewinds past previous sample
    }
    for i, raw in enumerate(stream, 1):
        if i in changes:
            body = bytearray(base64.b64decode(raw[5:]))
            offset, fmt, value = changes[i]
            struct.pack_into(fmt, body, 24 + offset, value)
            raw = envelope(body[1], body[24:-4], i,
                           struct.unpack_from("<Q", body, 16)[0])
        yield raw


class SessionTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.source = self.root / "capture"
        self.replay = self.root / "replay"
        self.build = self.root / "build"
        self.build.mkdir()
        self.manifest = self.build / "build-manifest.json"
        self.package("observe")

    def package(self, mode):
        write_json(self.manifest, {
            "project": "fishbot_chassis", "target": "esp32s3",
            "version": "1.1.0", "sdk": {"version": "v6.1.1"},
            "commit": COMMIT, "config_sha256": CONFIG,
            "mode": mode, "commissioned": False,
            "physical_shutdown": "NOT_VERIFIED",
            "artifacts": {"fishbot_chassis.bin": {
                "bytes": len(BIN), "sha256": SHA}},
        })
        (self.build / "fishbot_chassis.bin").write_bytes(BIN)
        sums = (f"{digest(self.manifest)['sha256']}  build-manifest.json\n"
                f"{SHA}  fishbot_chassis.bin\n")
        (self.build / "SHA256SUMS").write_bytes(sums.encode())

    def archive(self, stream):
        raw = b"\r\n".join(stream) + b"\r\n"
        serial = [("open", b"", PORT), ("data", raw[:1000], {}),
                  ("data", raw[1000:], {})]
        clock = [1000, 10000, 60000010000]
        stamps = ["2026-12-15T03:00:00+00:00", "2026-12-15T03:01:00+00:00"]
        with (patch.object(capture, "_serial_data",
                           return_value=(s for s in serial)),
              patch.object(capture.time, "monotonic_ns", side_effect=clock),
              patch("tools.telemetry.__main__._now", side_effect=stamps),
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(telemetry(["capture", "--port", "virtual",
                                       "--out", str(self.source)]), 0)
            self.assertEqual(telemetry(["replay", str(self.source),
                                        "--out", str(self.replay),
                                        "--chunk-size", "311"]), 0)

    def check(self, expected, device=DEVICE.hex(), readback=SHA, build=None):
        from check_session import main
        args = [str(self.source), str(self.replay), str(build or self.build),
                "--device-id", device, "--readback-sha256", readback]
        with contextlib.redirect_stdout(io.StringIO()) as out:
            status = main(args)
        result = json.loads(out.getvalue())
        self.assertEqual(status, expected, result)
        self.assertEqual(result["hardware_qualification"], "NOT_ISSUED")
        self.assertEqual(result["physical_shutdown"], "NOT_VERIFIED")
        return result

    def test_window_and_binding(self):
        self.archive(wire())
        result = self.check(0)
        self.assertEqual(result["identity"]["mode"], 0)
        self.assertEqual(result["counts"]["sample"], 1200)
        self.assertEqual(result["min_bytes"]["diag_stack"], 1234)
        self.assertEqual(result["max_tx_gap_us"], 50000)
        self.check(2, device="0" * 32)
        self.check(2, device="b" * 32)
        self.check(2, readback="f" * 64)
        self.package("serial")
        self.assertEqual(self.check(2)["error"], "FB1 identity mismatch")
        self.package("observe")
        (self.build / "fishbot_chassis.bin").write_bytes(b"different")
        self.check(2)

    def test_serial_idle_window_and_mode_binding(self):
        self.archive(wire(mode=1))
        self.assertEqual(self.check(2)["error"], "FB1 identity mismatch")
        self.package("serial")
        result = self.check(0)
        self.assertEqual(result["identity"]["mode"], 1)
        self.assertEqual(result["counts"]["sample"], 1200)
        self.assertFalse(result["issues"])
        for bad in ("unknown", 1, True):
            with self.subTest(mode=bad):
                self.package(bad)
                self.assertEqual(self.check(2)["error"],
                                 "unexpected build profile")

    def test_serial_permission_rejected_even_without_output(self):
        self.package("serial")
        self.archive(wire(mode=1, permitted_at=603))
        result = self.check(1)
        self.assertEqual(set(result["issues"]), {"disabled"})
        self.assertEqual(result["issues"]["disabled"]["count"], 1)

    def test_measured_problems(self):
        self.archive(damaged(wire()))
        result = self.check(1, build=self.manifest)
        self.assertTrue({"encoder", "disabled", "samples_dropped",
                         "sensor_mask", "echo_conversion", "imu_time",
                         "timing", "diag_stack", "imu_sequence", "imu_fused",
                         "voltage_filter", "publication_order"}
                        <= result["issues"].keys(),
                        result)

    def test_short_input(self):
        self.archive(list(wire())[:40])
        self.assertIn("duration", self.check(1)["issues"])

    def test_wrong_parent_and_origin(self):
        self.archive(list(wire())[:40])
        path = self.replay / "manifest.json"
        data = json.loads(path.read_bytes())
        for field, value in (("operation", "analyze"), ("source", "file"),
                             ("origin", "mock"), ("parent_manifest", {}),
                             ("window", {"segment": 0})):
            with self.subTest(field=field):
                write_json(path, dict(data, **{field: value}))
                self.check(2)

    def test_derived_files_are_recomputed(self):
        self.archive(list(wire())[:40])
        for folder in (self.source, self.replay):
            path = folder / "manifest.json"
            data = json.loads(path.read_bytes())
            item = folder / "encoder.csv"
            item.write_bytes(b"edited\n")
            data["files"][item.name] = digest(item)
            if folder == self.replay:
                data["parent_manifest"] = digest(self.source / path.name)
            write_json(path, data)
        self.assertIn("encoder.csv", self.check(1)["error"])
        (self.source / "raw.bin").write_bytes(b"edited\n")
        self.check(1)


if __name__ == "__main__":
    unittest.main()
