"""Local-only FBV1 station regression. Never enumerate or open real ports."""
import base64
from http.client import HTTPConnection
import json
from pathlib import Path
import queue
import struct
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import zlib


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.station import link, server
from tools.station.server import Server
from tools.telemetry.protocol import Decoder


BOOT = 0x89123456789ABCDE
VECTOR = bytes.fromhex(
    "46425631debc9a7856341289807060504030201021436587d4fe5100d2f902003165a315")


def frame(n, state=1, *, mode=1, boot=BOOT, seq=None, permitted=True,
          cycle=None):
    if not n:
        kind = 1
        payload = struct.pack("<16s40s64s12s24s12sIBB", b"x" * 16, b"a" * 40,
                              b"b" * 64, b"1.1.0", b"v6.1.1", b"4WD V2",
                              10000, mode, 0)
    else:
        kind = 2
        payload = bytearray(207)
        cycle = n * 5 if cycle is None else cycle
        end = cycle * 10000
        struct.pack_into("<I5Q", payload, 0, cycle, end - 100, end - 50,
                         end, end + 100, end)
        flags = 7 if state == 3 else 0x37
        if permitted and state in (2, 3):
            flags |= 0x200
        struct.pack_into("<5BH", payload, 84, 15, 15, 3, state, 0, flags)
        if state == 3:
            struct.pack_into("<B", payload, 92, 15)
            struct.pack_into("<4h", payload, 96, -30, 30, -30, 30)
    tx_us = end + 200 if n else 200
    body = (struct.pack("<BBHQIQ", 1, kind, len(payload), boot,
                        n if seq is None else seq, tx_us) + payload)
    raw = body + struct.pack("<I", zlib.crc32(body))
    return b"@FB1 " + base64.b64encode(raw) + b"\n"


class Fake:
    """Never address the OS serial subsystem, even on test failure."""
    in_waiting = 0

    def __init__(self):
        self.writes = []
        self.rx = queue.Queue()
        self.closed = False

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def read(self, size):
        try:
            block = self.rx.get(timeout=.01)
        except queue.Empty:
            return b""
        if isinstance(block, Exception):
            raise block
        return block

    def close(self):
        self.closed = True


class TestStation(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.patch(link.capture, "ports", lambda: [{"port": "virtual"}])
        self.device = Fake()
        self.patch(link.capture, "_open", lambda port: self.device)
        self.app = link.Link(self.folder.name)
        self.addCleanup(self.app.disconnect)
        self.app._serial = self.device
        self.clock = 10.
        self.patch(link, "time", self)
        self.decoder = Decoder()

    def patch(self, mod, name, value):
        p = patch.object(mod, name, value)
        self.addCleanup(p.stop)
        p.start()

    def strftime(self, fmt):
        return time.strftime(fmt)

    def monotonic(self):
        return self.clock

    def feed(self, *a, **kw):
        self.clock += .05
        for row in self.decoder.feed(frame(*a, **kw)):
            self.app._accept(row, self.clock)
            self.app._save(row)

    def start(self, mode=1):
        self.feed(0, mode=mode)
        self.feed(1)
        self.feed(2)
        self.assertFalse(self.app.state()["ready"])
        self.feed(3)
        self.assertFalse(self.device.writes)
        self.epoch = self.app.state()["drive_epoch"]

    def first_armed(self):
        self.start()
        self.app.drive(100, 0, 0, self.epoch)
        self.assertFalse(self.device.writes)
        self.feed(4)
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(5, 2)
        self.assertEqual([1], [v[30] for v in self.device.writes])
        self.assertTrue(self.app.state()["ready"])

    def running(self):
        self.first_armed()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(6, 2)
        self.assertEqual([1, 2], [v[30] for v in self.device.writes])
        self.feed(7, 3)
        self.assertEqual([1, 2, 2], [v[30] for v in self.device.writes])
        self.assertTrue(self.app.state()["ready"])

    def check_stop(self):
        self.assertEqual(self.device.writes[-1][30], 3)
        self.assertEqual(self.device.writes[-1][24:30], bytes(6))
        self.assertNotEqual(self.app.state()["drive_epoch"], self.epoch)
        self.assertEqual(self.app.state()["target"], [0, 0, 0])
        with self.assertRaises(ValueError):
            self.app.drive(100, 0, 0, self.epoch)

    def test_vector(self):
        sample = dict(end=0x1020304050607080, cycle=0x87654321, boot_id=BOOT)
        self.assertEqual(link.packet(sample, 2, (-300, 81, -1582)), VECTOR)

    def test_observe_never_writes(self):
        self.start(0)
        self.assertFalse(self.app.state()["ready"])
        with self.assertRaises(ValueError):
            self.app.drive(10, 0, 0, self.epoch)
        self.app.stop()
        self.app.disconnect()
        self.assertFalse(self.device.writes)

    def test_motion_echo_stop_and_revoke_old_button(self):
        self.running()
        for n, data in zip((4, 6, 7), self.device.writes):
            fields = struct.unpack("<4sQQIhhhBBI", data)
            self.assertEqual(fields[:4], (b"FBV1", BOOT, n * 50000, n * 5))
            self.assertEqual(fields[4:7], (0 if n == 4 else 100, 0, 0))
            self.assertEqual(fields[8], 0)
            self.assertEqual(fields[9], zlib.crc32(data[:32]))
        self.app.stop()
        self.check_stop()
        self.assertEqual(self.app.state()["sample"]["boot_id"], str(BOOT))
        for n in range(8, 16):
            self.feed(n)
        self.assertTrue(self.app.state()["ready"])
        self.check_stop()
        self.assertEqual(len(self.device.writes), 4)

    def test_inflight_press_cancel(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.app.stop()
        self.feed(4)
        self.assertEqual([v[30] for v in self.device.writes], [3])

    def test_aborted_arm_does_not_retry(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4)
        self.feed(5)
        self.feed(6)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def pending_arm(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4, cycle=21)
        deadline = self.app._command_deadline
        self.feed(5, cycle=25)
        self.assertEqual(self.app._command_deadline, deadline)
        self.assertEqual([w[30] for w in self.device.writes], [1])

    def test_one_idle_in_transit_before_arm_ack(self):
        self.pending_arm()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(6, 2)
        self.assertEqual([w[30] for w in self.device.writes], [1])
        self.feed(7, 2)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2])
        self.assertEqual(self.device.writes[-1][12:20],
                         struct.pack("<Q", 350000))

    def test_second_idle_does_not_rearm(self):
        self.pending_arm()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(6, cycle=28)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

    def test_release_during_arm_response(self):
        self.pending_arm()
        self.app.stop()
        self.feed(6, 2)
        self.feed(7, 2)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

    def test_release_before_second_armed(self):
        self.first_armed()
        self.app.stop()
        self.feed(6, 2)
        self.feed(7, 2)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_cannot_inherit_running_without_arm(self):
        self.start()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(4, 3)
        self.assertEqual([v[30] for v in self.device.writes], [3])
        self.check_stop()

    def test_cannot_inherit_running_after_arm(self):
        self.start()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(4)
        self.feed(5, 3)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_run_before_first_drive(self):
        self.first_armed()
        self.feed(6, 3)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_idle_before_first_drive(self):
        self.first_armed()
        self.feed(6, 1)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_same_cycle_armed_cannot_issue_drive(self):
        self.first_armed()
        self.feed(5, 2, seq=6)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_host_expired_before_first_drive(self):
        self.first_armed()
        self.clock = self.app._expiry
        self.app._tick(self.clock)
        self.feed(6, 2)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_device_expired_before_first_drive(self):
        self.first_armed()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(8, 2, seq=6)
        self.assertEqual([v[30] for v in self.device.writes], [1, 3])
        self.check_stop()

    def test_renewal_past_original_expiry(self):
        self.running()
        for n in range(8, 18):
            self.app.drive(100, 0, 0, self.epoch)
            self.feed(n, 3)
            self.assertEqual(self.device.writes[-1][30], 2)
        self.assertEqual(len(self.device.writes), 13)
        self.app.stop()
        self.check_stop()

    def test_timeout_fresh_telemetry(self):
        self.running()
        self.clock = self.app._expiry
        self.app._tick(self.clock)
        self.check_stop()

    def test_invalid_limits(self):
        self.start()
        for target in ((-312, 0, 0), (311, 1, 0), (0, 0, -1583),
                       (True, 0, 0), (15.0, 0, 0), (0, None, 0)):
            with self.assertRaises(ValueError):
                self.app.drive(*target, self.app.state()["drive_epoch"])
        with self.assertRaises(ValueError):
            self.app.drive(20, 0, 0, self.app.state()["drive_epoch"],
                           received=self.clock - .2)
        self.assertFalse(self.device.writes)

    def test_feedback_watchdog(self):
        self.running()
        self.app.drive(100, 0, 0, self.epoch)
        self.clock += .051
        self.app.drive(100, 0, 0, self.epoch)
        self.clock += .1
        self.assertFalse(self.app.state()["ready"])
        self.check_stop()

    def test_fault_and_dropout(self):
        self.running()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(8, 5)
        self.check_stop()

    def test_missing_permission(self):
        self.running()
        self.app.drive(100, 0, 0, self.epoch)
        self.feed(8, 3, permitted=False)
        self.check_stop()

    def test_health_fault_cancels_motion(self):
        self.running()
        health = dict(kind="health", segment=self.app._sample["segment"],
                      boot_id=BOOT, quality=[], faults=0, timing_faults=0,
                      driver_off_failures=1, off_failures=0)
        self.app._accept(health, self.clock)
        self.check_stop()
        for n in range(8, 13):
            self.feed(n, 1)
        self.assertFalse(self.app.state()["ready"])

    def test_bad_frame(self):
        self.running()
        for row in self.decoder.feed(b"@FB1 !\n"):
            self.app._accept(row, self.clock)
        self.check_stop()

    def test_reboot_no_old_output(self):
        self.running()
        self.feed(8, boot=BOOT + 1)
        self.assertFalse(self.app.state()["ready"])
        self.assertIsNone(self.app.state()["identity"])
        self.assertNotEqual(self.epoch, self.app.state()["drive_epoch"])
        self.assertEqual(len(self.device.writes), 3)

    def test_disconnect_while_driving(self):
        self.running()
        self.app.disconnect()
        self.check_stop()
        self.assertTrue(self.device.closed)
        self.assertFalse(self.app.state()["connected"])

    def test_real_reader_with_fake_stream(self):
        self.app.disconnect()
        with self.assertRaises(ValueError):
            self.app.connect("not-present")
        self.app.connect("virtual")
        with self.assertRaises(ValueError):
            self.app.connect("virtual")
        self.device.rx.put(frame(0)[:18])
        self.device.rx.put(frame(0)[18:] + frame(1))
        self.device.rx.put(OSError("unplugged"))
        self.app._worker.join(1)
        self.assertFalse(self.app.state()["connected"])
        self.assertEqual(self.app.state()["seq"], 1)
        self.assertIn("unplugged", self.app.state()["error"])
        self.assertFalse(self.device.writes)

    def test_record_and_export(self):
        with self.assertRaises(ValueError):
            link.Link(ROOT)
        with self.assertRaises(FileNotFoundError):
            self.app.export()
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.app.record(True)
        self.feed(4)
        self.app.record(False)
        stream, length = self.app.export()
        with stream:
            content = stream.read()
        self.assertEqual(len(content), length)
        rows = list(map(json.loads, content.splitlines()))
        self.assertEqual(rows[0]["kind"], "identity")
        self.assertEqual(rows[1]["station_target"], [0, 0, 0])
        self.assertEqual(rows[-1]["station_target"], [20, 0, 0])
        self.assertEqual(rows[-1]["boot_id"], BOOT)

    def serve(self):
        srv = Server(self.app, 0)
        self.addCleanup(srv.server_close)
        self.assertEqual(srv.server_address[0], "127.0.0.1")
        worker = threading.Thread(target=srv.serve_forever, args=(.01,))
        worker.start()
        self.addCleanup(worker.join, 1)
        self.addCleanup(srv.shutdown)
        self.patch(server, "time", self)

        def call(path="/api/stop", body=b"{}", **headers):
            conn = HTTPConnection(*srv.server_address, timeout=2)
            origin = f"http://127.0.0.1:{srv.server_port}"
            h = {"Content-Type": "application/json", "Origin": origin,
                 "X-FishBot": "1", **headers}
            conn.request("GET" if body is None else "POST", path, body, h)
            response = conn.getresponse()
            data = response.read()
            conn.close()
            return response.status, data

        return call

    def test_http_drive_until_release(self):
        self.start()
        call = self.serve()
        state = json.loads(call("/api/state", None)[1])
        body = json.dumps(dict(vx=311, vy=0, wz=1582,
                               drive_epoch=state["drive_epoch"]))
        self.assertEqual(call("/api/drive", body)[0], 200)
        self.feed(4)
        self.assertEqual(call("/api/drive", body)[0], 200)
        self.feed(5, 2)
        self.assertEqual([w[30] for w in self.device.writes], [1])
        self.assertEqual(call("/api/drive", body)[0], 200)
        self.feed(6, 2)
        self.feed(7, 3)
        self.assertEqual(call("/api/stop")[0], 200)
        self.assertEqual(call("/api/drive", body)[0], 400)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2, 2, 3])
        self.check_stop()

    def test_loopback_scope(self):
        self.start(0)
        call = self.serve()
        for route in ("/", "/station.js", "/station.css"):
            status, data = call(route, None)
            self.assertEqual(status, 200)
            self.assertTrue(data)
        self.assertEqual(call()[0], 200)
        self.assertEqual(call(Host="other.local")[0], 403)
        self.assertEqual(call(Origin="null")[0], 403)
        self.assertEqual(call(**{"X-FishBot": "0"})[0], 403)
        self.assertEqual(call(body=b"x" * 1025)[0], 400)
        duplicate = b'{"enabled":true,"enabled":false}'
        self.assertEqual(call("/api/record", duplicate)[0], 400)
        self.assertEqual(call("/api/pwm")[0], 404)
        self.assertEqual(call("/../config/chassis.json", None)[0], 404)
        self.assertEqual(call("/api/export", None)[0], 404)
        self.assertEqual(call("/api/record", b'{"enabled":true}')[0], 200)
        self.assertEqual(call("/api/export", None)[0], 200)
        status, raw = call("/api/state", None)
        self.assertEqual(status, 200)
        self.assertTrue(json.loads(raw)["recording"])
        self.assertFalse(self.device.writes)


if __name__ == "__main__":
    unittest.main()
