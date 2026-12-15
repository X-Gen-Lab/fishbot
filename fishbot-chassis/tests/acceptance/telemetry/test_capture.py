"""Independent FB1 framing, read-only serial simulation and archive tests."""
import base64
import contextlib
import csv
import errno
import io
import json
import os
from pathlib import Path
import struct
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from tools.telemetry import capture
from tools.telemetry.__main__ import main
from tools.telemetry.replay import verify


DEVICE = bytes(range(16))


def frame(kind, seq, payload, boot=1):
    packet = (struct.pack("<BBHQIQ", 1, kind, len(payload), boot, seq,
                          1000 * seq) + payload)
    packet += struct.pack("<I", zlib.crc32(packet))
    return b"@FB1 " + base64.b64encode(packet) + b"\r\n"


def identity(device=DEVICE, boot=1):
    payload = struct.pack("<16s40s64s12s24s12sIBB", device, b"a" * 40,
                          b"b" * 64, b"1.1.0", b"v6.1.1", b"4WD V2",
                          10000, 0, 0)
    return frame(1, 1, payload, boot)


def sample(seq, cycle):
    payload = bytearray(207)
    now = seq * 1000 - 250
    struct.pack_into("<I5Q", payload, 0, cycle, now, now + 50, now + 100,
                     now + 200, now + 100)
    struct.pack_into("<5BH", payload, 84, 15, 15, 3, 1, 0, 0x37)
    return frame(2, seq, payload)


HEALTH = frame(3, 2, bytes(183))
RAW = identity() + HEALTH


def rows(path):
    return [json.loads(row) for row in path.read_bytes().splitlines()]


class Clock:
    def __init__(self):
        self.t = 0

    def monotonic(self):
        self.t += 0.01
        return self.t

    def monotonic_ns(self):
        return int(self.t * 1e9)

    def sleep(self, delay):
        self.t += delay


def adapter(port="COM5", location="1-2"):
    return SimpleNamespace(device=port, vid=0x1a86, pid=0x7523,
                           serial_number=None, location=location)


class Virtual:
    """The constructor sees config before open. Any TX is a test failure."""

    def __init__(self, sessions, devices):
        self.sessions = iter(sessions)
        self.devices = iter(devices)
        self.connected = False
        self.opened = []
        self.tx = 0

    def comports(self):
        return next(self.devices)

    def Serial(self, **kwargs):
        assert kwargs == dict(port=None, baudrate=115200, bytesize=8,
                              parity="N", stopbits=1, timeout=0.05,
                              xonxoff=False, rtscts=False, dsrdtr=False,
                              exclusive=True)
        self.dtr = self.rts = True
        return self

    def open(self):
        assert not self.connected and not self.dtr and not self.rts
        self.connected = True
        self.opened.append(self.port)
        self.stream = iter(next(self.sessions))
        self.tail = b""

    def read(self, n):
        assert self.connected and not self.dtr and not self.rts
        block = self.tail or next(self.stream, b"")
        if isinstance(block, BaseException):
            raise block
        self.tail = block[n:]
        return block[:n]

    def write(self, data):
        self.tx += len(data)
        raise AssertionError("unexpected transmission")

    def close(self):
        self.connected = False


class CaptureTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root / "record"

    def cli(self, *args, status=0, raw=b"", out=None):
        out = out or self.out
        stdin = SimpleNamespace(buffer=io.BytesIO(raw))
        output, errors = io.StringIO(), io.StringIO()
        argv = [str(a) for a in (*args, "--out", out)]
        with (patch("sys.stdin", stdin), contextlib.redirect_stdout(output),
              contextlib.redirect_stderr(errors)):
            actual = main(argv)
        self.assertEqual(actual, status, (output.getvalue(), errors.getvalue()))
        if status in (0, 1):
            self.assertEqual(verify(out)["complete"], not status)
        return output.getvalue(), errors.getvalue()

    def serial(self, device, *args, status=0):
        with (patch.object(capture, "_serial", return_value=(device, device)),
              patch.object(capture, "time", Clock())):
            result = self.cli("capture", "--port", "COM5", "--seconds", 1,
                              *args, status=status)
        self.assertFalse(device.connected)
        self.assertEqual(device.tx, 0)
        return result

    def test_port_zero_transmission(self):
        device = Virtual([[RAW[:1], RAW[1:100], RAW[100:]]], [[adapter()]])
        self.serial(device, "--usb", "1a86:7523", "--device-id", DEVICE.hex())
        self.assertEqual(device.opened, ["COM5"])
        data = verify(self.out)
        self.assertEqual(data["source"], "serial")
        self.assertEqual(data["connections"][0]["location"], "1-2")
        self.assertEqual((self.out / "raw.bin").read_bytes(), RAW)
        arrivals = rows(self.out / "arrival.jsonl")
        self.assertEqual([a["offset"] for a in arrivals], [0, 0, 1, 100])
        self.assertEqual(sum(a["length"] for a in arrivals), len(RAW))

    if sys.platform.startswith("linux"):
        def test_pyserial_pty(self):
            import pty
            import select

            master, slave = pty.openpty()
            self.addCleanup(os.close, master)
            self.addCleanup(os.close, slave)
            port = os.ttyname(slave)
            stub = dict(port=port, usb=None, serial_number=None, location=None)
            open_receiver = capture._open

            def opened(name):
                receiver = open_receiver(name)
                self.addCleanup(receiver.close)
                self.assertFalse(receiver.dtr or receiver.rts)
                self.assertEqual(os.write(master, RAW), len(RAW))
                return receiver

            with (patch.object(capture, "ports", return_value=[stub]),
                  patch.object(capture, "_open", opened),
                  patch.object(capture, "time", Clock())):
                self.cli("capture", "--port", port, "--seconds", "0.06",
                         "--origin", "synthetic")
            self.assertEqual((self.out / "raw.bin").read_bytes(), RAW)
            self.assertFalse(select.select([master], [], [], 0.05)[0])

    def test_reconnect_separates_sessions(self):
        device = Virtual([[RAW, b"@FB1 xyz", OSError("removed")], [RAW]],
                         [[adapter()], [adapter("COM8")]])
        self.serial(device, status=1)
        self.assertEqual(device.opened, ["COM5", "COM8"])
        data = verify(self.out)
        self.assertIn("disconnect", data["reasons"])
        self.assertIn("decode_error", data["reasons"])
        self.assertEqual(len(data["segments"]), 2)
        self.assertEqual(rows(self.out / "issues.jsonl")[0]["code"],
                         "truncated")
        dest = self.root / "new"
        self.cli("replay", self.out, "--chunk-size", 1, status=1, out=dest)
        self.compare(dest)

    def test_ambiguous_and_missing_adapter(self):
        self.serial(Virtual([], [[], []]), "--retries", 1, status=1)
        self.assertIn("no_valid_frames", verify(self.out)["reasons"])
        self.out = self.root / "ambiguous"
        device = Virtual([], [[adapter(), adapter(location="1-3")]])
        _, errors = self.serial(device, status=2)
        self.assertIn("ambiguous", errors)
        self.assertFalse(device.opened)

    def test_interrupted(self):
        device = Virtual([[RAW, KeyboardInterrupt()]], [[adapter()]])
        self.serial(device, status=1)
        self.assertEqual((self.out / "raw.bin").read_bytes(), RAW)
        self.assertIn("interrupted", verify(self.out)["reasons"])

    def test_disk_full_preserves_unfinished_prefix(self):
        append = capture._append

        def fail(raw, index, event, block, details):
            if raw.tell():
                raise OSError(errno.ENOSPC, "disk full")
            append(raw, index, event, block, details)

        with patch.object(capture, "_append", fail):
            device = Virtual([[identity(), HEALTH]], [[adapter()]])
            _, errors = self.serial(device, status=2)
        self.assertIn("disk full", errors)
        self.assertEqual((self.out / "raw.bin").read_bytes(), identity())
        self.assertFalse(json.loads(
            (self.out / "manifest.json").read_bytes())["complete"])
        with self.assertRaises(ValueError):
            verify(self.out)

    def compare(self, other):
        for name in verify(self.out)["files"]:
            self.assertEqual((self.out / name).read_bytes(),
                             (other / name).read_bytes(), name)

    def test_file_pipe_replay_and_window(self):
        filename = self.root / "input.bin"
        filename.write_bytes(RAW)
        self.cli("capture", "--input", filename, "--origin", "synthetic")
        pipe = self.root / "pipe"
        self.cli("capture", "--input", "-", "--chunk-size", 1,
                 "--origin", "synthetic", raw=RAW, out=pipe)
        self.assertNotEqual(verify(pipe)["capture_id"],
                            verify(self.out)["capture_id"])
        for name in verify(self.out)["files"]:
            if name != "arrival.jsonl":
                self.assertEqual((pipe / name).read_bytes(),
                                 (self.out / name).read_bytes(), name)
        play = self.root / "play"
        with patch("tools.telemetry.replay.time.sleep") as wait:
            self.cli("replay", self.out, "--speed", 2, out=play)
            wait.assert_called_once_with(0.0005)
        self.compare(play)
        step = self.root / "step"
        with patch("builtins.input", return_value="") as pause:
            self.cli("replay", self.out, "--step", out=step)
            self.assertEqual(pause.call_count, 2)
        self.compare(step)
        for command in ("analyze", "export"):
            dest = self.root / command
            self.cli(command, self.out, "--from-us", 2000,
                     "--to-us", 3000, "--segment", 0, out=dest)
            frames = (dest / "frames.csv").read_bytes().splitlines()
            self.assertEqual(len(frames), 2)
            self.assertIn(b"health", frames[1])
            self.assertEqual(len(rows(dest / "records.jsonl")), 2)

    def test_tampering_and_overwrite(self):
        self.cli("capture", "--input", "-", raw=RAW)
        self.cli("capture", "--input", "-", raw=b"other", status=2)
        self.assertEqual((self.out / "raw.bin").read_bytes(), RAW)
        for name in ("raw.bin", "arrival.jsonl", "records.jsonl",
                     "metrics.json", "frames.csv", "report.html"):
            path = self.out / name
            saved = path.read_bytes()
            path.write_bytes(saved[:-1])
            dest = self.root / "tampered"
            self.cli("replay", self.out, out=dest, status=2)
            self.assertFalse(dest.exists())
            path.write_bytes(saved)

    def test_window_preserves_delayed_faults(self):
        # Missing M2 at cycle 3 becomes visible after both window samples.
        event = bytearray(89)
        struct.pack_into("<IQI4B", event, 0, 1, 2300, 3, 3, 5, 13, 7)
        health = bytearray(183)
        struct.pack_into("<Q", health, 144, 2300)
        health[-3:] = bytes((13, 7, 1))
        raw = (identity() + sample(2, 1) + sample(3, 6)
               + frame(4, 4, event) + frame(3, 5, health))
        self.cli("capture", "--input", "-", raw=raw)
        dest = self.root / "window"
        self.cli("analyze", self.out, "--from-us", 1900, "--to-us", 3100,
                 out=dest)
        with (dest / "encoder.csv").open() as f:
            first, last = csv.DictReader(f)
        self.assertEqual(first["source_seq"], "1")
        self.assertEqual(last["m2_delta"], "")
        self.assertIn("event_invalid", last["quality"])
        with (dest / "faults.csv").open() as f:
            faults = {r["type"]: r["at_us"] for r in csv.DictReader(f)}
        self.assertEqual(faults["event"], "2300")
        self.assertEqual(faults["first"], "2300")
        self.assertEqual(len((dest / "health.csv").read_bytes().splitlines()),
                         1)

    def test_bad_streams_cannot_pass(self):
        cases = [
            (b"", "no_valid_frames"),
            (b"garbage\n", "no_valid_frames"),
            (identity(), "no_observations"),
            (HEALTH, "missing_identity"),
            (identity(bytes(16)) + HEALTH, "unknown_device"),
            (RAW[:-1], "decode_error"),
            (RAW + b"@FB1 xyz\n" + frame(3, 3, bytes(183)), "decode_error"),
            (RAW + frame(3, 4, bytes(183)), "frame_gap"),
        ]
        for i, (raw, reason) in enumerate(cases):
            out = self.root / str(i)
            self.cli("capture", "--input", "-", raw=raw, status=1, out=out)
            self.assertIn(reason, verify(out)["reasons"])
            self.assertEqual((out / "raw.bin").read_bytes(), raw)
        self.cli("capture", "--input", "-", "--device-id", "f" * 32,
                 raw=RAW, status=1)
        self.assertIn("device_mismatch", verify(self.out)["reasons"])


if __name__ == "__main__":
    unittest.main()
