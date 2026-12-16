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
from tools.station import link, recovery, server
from tools.station.__main__ import imu_profile
from tools.station.server import Server
from tools.telemetry.protocol import Decoder, PAYLOADS


BOOT = 0x89123456789ABCDE
VECTOR = bytes.fromhex(
    "46425631debc9a7856341289807060504030201021436587d4fe5100d2f902003165a315")


def frame(n, state=1, *, mode=1, boot=BOOT, seq=None, permitted=True,
          cycle=None, stalled=False, after_grant=False, arm_deferred=False):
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
        if after_grant:
            flags |= 0x800
        if arm_deferred:
            flags |= 0x1000
        struct.pack_into("<5BH", payload, 84, 15, 15, 3, state, 0, flags)
        if state == 3:
            struct.pack_into("<B", payload, 92, 15)
            struct.pack_into("<4h", payload, 96, -30, 30, -30, 30)
        if stalled:
            # FAULT invalidates odometry. The four raw counters remain valid.
            struct.pack_into("<5BHB", payload, 84, 15, 0, 3, 5, 8, 0x33, 1)
    tx_us = end + 200 if n else 200
    body = (struct.pack("<BBHQIQ", 1, kind, len(payload), boot,
                        n if seq is None else seq, tx_us) + payload)
    raw = body + struct.pack("<I", zlib.crc32(body))
    return b"@FB1 " + base64.b64encode(raw) + b"\n"


def health(boot, stalled=False):
    fields = dict(cycle=20)
    if stalled:
        fields.update(first_fault=1, first_reason=8, first_valid=15,
                      first_cycle=5, faults=1)
    data = b"".join(fmt.pack(fields[key]) if key in fields else bytes(fmt.size)
                    for key, fmt in PAYLOADS[3][1])
    body = struct.pack("<BBHQIQ", 1, 3, len(data), boot, 4, 200000) + data
    return b"@FB1 " + base64.b64encode(
        body + struct.pack("<I", zlib.crc32(body))) + b"\n"


class Fake:
    """Never address the OS serial subsystem, even on test failure."""
    in_waiting = 0

    def __init__(self):
        self.writes = []
        self.rx = queue.Queue()
        self.closed = False
        self.dtr = False
        self.pulses = []
        self.on_reset = None

    @property
    def rts(self):
        return self.pulses[-1] if self.pulses else False

    @rts.setter
    def rts(self, level):
        self.pulses.append(level)
        if not level and self.on_reset:
            self.on_reset()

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

    def test_defer_until_first_usable_idle_endpoint(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        expiry = self.app._expiry
        self.feed(4, cycle=195, arm_deferred=True)
        self.feed(5, cycle=201, arm_deferred=True)
        self.assertFalse(self.device.writes)
        self.assertIsNone(self.app._command_deadline)
        self.assertEqual(self.app._expiry, expiry)
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(6, cycle=206)
        self.feed(7, 2, cycle=211, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2])
        self.assertEqual(self.device.writes[0][12:20],
                         struct.pack("<Q", 2060000))

    def test_busy_slot_defers_first_arm_without_renewal(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        expiry = self.app._expiry
        self.decoder.feed(b"x" * 119 + b"\n")
        self.feed(4)
        self.assertFalse(self.device.writes)
        self.assertIsNone(self.app._command_deadline)
        self.assertEqual(self.app._expiry, expiry)
        self.decoder.feed(b"x" * 100 + b"\n")
        self.feed(5)
        self.assertEqual([w[30] for w in self.device.writes], [1])
        self.assertEqual(self.device.writes[0][12:20],
                         struct.pack("<Q", 250000))
        self.app.drive(20, 0, 0, self.epoch)
        self.decoder.feed(b"x" * 119 + b"\n")
        self.feed(6, 2, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2])

    def test_busy_slot_respects_release(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.decoder.feed(b"x" * 101 + b"\n")
        self.feed(4)
        self.assertFalse(self.device.writes)
        self.app.stop()
        self.feed(5)
        self.assertEqual([w[30] for w in self.device.writes], [3])
        self.check_stop()

    def test_deferred_arm_respects_release(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4, arm_deferred=True)
        self.app.stop()
        self.feed(5)
        self.assertEqual([w[30] for w in self.device.writes], [3])
        self.check_stop()

    def test_deferred_arm_respects_expiry(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4, arm_deferred=True)
        self.feed(5, arm_deferred=True)
        self.clock = self.app._expiry
        self.app._tick(self.clock)
        self.feed(6)
        self.assertEqual([w[30] for w in self.device.writes], [3])
        self.check_stop()

    def test_deferred_idle_after_arm_does_not_retry(self):
        self.pending_arm()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(6, arm_deferred=True)
        self.feed(7)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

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

    def test_buffered_idle_before_arm_ack(self):
        self.start()
        self.app.drive(3, 0, 0, self.epoch)
        self.feed(4)
        deadline = self.app._command_deadline
        expiry = self.app._expiry
        # Five device cycles apart, only 31 ms apart at the receiver.
        self.clock -= .019
        self.feed(5)
        self.assertEqual([w[30] for w in self.device.writes], [1])
        self.assertEqual(self.app._command_deadline, deadline)
        self.assertEqual(self.app._expiry, expiry)
        self.feed(6, 2, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2])

    def test_buffered_idle_cannot_hide_late_ack_or_skip_slot(self):
        old = dict(tx_us=34760657, cycle=3471)
        row = dict(end=34805144, cycle=3476)
        self.assertTrue(link._arm_in_transit(old, row, .031, 10000))
        self.assertFalse(link._arm_in_transit(old, row, .050, 10000))
        self.assertFalse(link._arm_in_transit(old, row, -.001, 10000))
        self.assertFalse(link._arm_in_transit(
            old, dict(row, cycle=3477), .031, 10000))
        self.assertFalse(link._arm_in_transit(
            old, dict(row, end=34810658), .031, 10000))

    def test_first_proven_armed_endpoint_after_pending_idle(self):
        self.pending_arm()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(6, 2, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2])
        self.assertEqual(self.device.writes[-1][12:20],
                         struct.pack("<Q", 300000))
        self.feed(7, 3)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2, 2])

    def test_grant_proof_does_not_extend_arm_deadline(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4)
        self.feed(8, 2, seq=5, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

    def test_grant_proof_without_permission_stops(self):
        self.start()
        self.app.drive(20, 0, 0, self.epoch)
        self.feed(4)
        self.feed(5, 2, permitted=False, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

    def test_grant_proof_cannot_restore_released_demand(self):
        self.pending_arm()
        self.app.stop()
        self.feed(6, 2, after_grant=True)
        self.assertEqual([w[30] for w in self.device.writes], [1, 3])
        self.check_stop()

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

    def feedback(self, n, state, **fields):
        self.clock += .05
        row, = self.decoder.feed(frame(n, state))
        row.update(fields)
        self.app._accept(row, self.clock)

    def test_drive_evidence_without_recording(self):
        self.assertIsNone(self.app.state()["last_drive"])
        self.running()
        first = self.app.state()["last_drive"]
        self.app.drive(100, 0, 0, self.epoch)
        self.feedback(8, 3, raw_counts=[0xffffffff, 0, 1, 0],
                      applied_ticks=[-48, 12, 70, -500])
        self.feedback(9, 3, raw_counts=[0, 0, 0, 0],
                      applied_ticks=[43, -44, 10, 50])
        self.app.drive(100, 0, 0, self.epoch)
        self.feedback(10, 5, reason=8, failed_wheel=2, valid=0,
                      raw_counts=[0, 1, 0, 0], applied_ticks=[500] * 4)
        self.check_stop()
        self.assertEqual(first["peak_ticks"], [30] * 4)
        self.assertIn("未检测到预期编码器进展", self.app.error)
        self.assertFalse(self.app.state()["recording"])
        self.assertEqual(self.app.state()["last_drive"], dict(
            target=[100, 0, 0], samples=3, peak_ticks=[48, 44, 70, 500],
            count_changed=[True, False, True, False], state=5, reason=8,
            failed_wheel=2))

    def test_no_false_drive_evidence_without_permission(self):
        self.first_armed()
        self.app.drive(100, 0, 0, self.epoch)
        self.feedback(6, 2, applied_ticks=[500] * 4)
        self.feedback(7, 3, permitted=False, raw_counts=[100] * 4)
        self.check_stop()
        summary = self.app.state()["last_drive"]
        self.assertEqual(summary["samples"], 0)
        self.assertEqual(summary["peak_ticks"], [0] * 4)
        self.assertFalse(any(summary["count_changed"]))

    def test_incomplete_feedback_is_not_a_peak(self):
        self.running()
        self.app.drive(100, 0, 0, self.epoch)
        self.feedback(8, 3, valid=13, raw_counts=[1] * 4,
                      applied_ticks=[500] * 4)
        self.check_stop()
        summary = self.app.state()["last_drive"]
        self.assertEqual(summary["samples"], 1)
        self.assertEqual(summary["peak_ticks"], [30] * 4)
        self.assertFalse(any(summary["count_changed"]))

    def test_drive_summary_survives_release_and_expiry(self):
        self.running()
        self.app.stop()
        self.feedback(8, 3, applied_ticks=[500] * 4)
        self.feedback(9, 4, reason=1)
        self.feedback(10, 1)
        summary = self.app.state()["last_drive"]
        self.assertEqual(summary["target"], [100, 0, 0])
        self.assertEqual(summary["peak_ticks"], [30] * 4)
        self.assertEqual(summary["reason"], 1)
        self.assertEqual(summary["state"], 4)
        self.feed(11)
        self.feed(12)
        self.app.drive(10, 0, 0, self.app.state()["drive_epoch"])
        self.feed(13)
        self.clock = self.app._expiry
        self.app._tick(self.clock)
        self.feedback(14, 4, reason=3)
        summary = self.app.state()["last_drive"]
        self.assertEqual(summary["target"], [10, 0, 0])
        self.assertEqual(summary["samples"], 0)
        self.assertEqual(summary["reason"], 3)
        self.app.disconnect()
        self.assertIsNone(self.app.state()["last_drive"])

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
        self.assertIsNone(self.app.state()["last_drive"])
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
        summary = json.loads(call("/api/state", None)[1])["last_drive"]
        self.assertEqual(summary["samples"], 1)
        self.assertEqual(summary["target"], [311, 0, 1582])
        self.assertEqual(call("/api/drive", body)[0], 400)
        self.assertEqual([w[30] for w in self.device.writes], [1, 2, 2, 3])
        self.check_stop()

    def test_poll_keeps_intervening_samples_and_stops_at_boot_change(self):
        self.start()
        for n in range(4, 14):
            self.feed(n)
        batch = self.app.state()["recent"]
        self.assertEqual([r["seq"] for r in batch], list(range(6, 14)))
        self.assertEqual([r["sample"]["cycle"] for r in batch],
                         list(range(30, 66, 5)))
        self.assertTrue(all(r["sample"]["boot_id"] == str(BOOT) for r in batch))
        self.feed(0, boot=BOOT+1)
        self.assertFalse(self.app.state()["recent"])
        self.assertFalse(self.device.writes)

    def test_poll_retains_sample_time_demand_and_unmodified_recording(self):
        self.running()
        self.app.stop()
        self.feed(8)
        batch = self.app.state()["recent"]
        self.assertEqual(batch[-2]["target"], [100, 0, 0])
        self.assertEqual(batch[-1]["target"], [0, 0, 0])
        self.assertNotIn("station_target", batch[-2]["sample"])

    def test_poll_breaks_integration_on_intervening_frame_error(self):
        self.start()
        self.app._accept(dict(kind="error"), self.clock)
        self.feed(4)
        self.feed(5)
        batch = self.app.state()["recent"]
        self.assertEqual([(r["seq"], r["gap"]) for r in batch],
                         [(4, True), (5, False)])
        self.assertFalse(self.device.writes)

    def test_profile_reduces_source_to_candidate_and_identity(self):
        path = Path(self.folder.name) / "profile.json"
        document = dict(status="candidate", mode="six", commissioned=False,
                        identity=dict(board="4WD V2"), candidate=dict())
        path.write_text(json.dumps(dict(document, windows=[1, 2, 3])))
        self.assertEqual(imu_profile(path), document)
        for update in [dict(status="accepted"), dict(commissioned=True),
                       dict(mode="test"), dict(candidate=[0.1]),
                       dict(candidate=dict(bias=float("nan")))]:
            path.write_text(json.dumps(dict(document, **update)))
            with self.assertRaises(ValueError):
                imu_profile(path)
        path.write_bytes(b" " * 262145)
        with self.assertRaises(ValueError):
            imu_profile(path)

    def test_loopback_scope(self):
        self.start(0)
        call = self.serve()
        for route in ("/", "/station.js", "/position.js", "/station.css"):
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

    def stalled(self):
        adapter = dict(port="virtual", usb="1a86:7523", location="test")
        self.patch(link.capture, "ports", lambda: [adapter.copy()])
        self.app._serial = None
        self.app.connect("virtual")
        with self.app._lock:
            self.feed(0)
            self.feed(1, stalled=True)
            self.feed(2, stalled=True)
            self.assertFalse(self.app.state()["can_recover"])
            self.feed(3, stalled=True)
            for row in self.decoder.feed(health(BOOT, stalled=True)):
                self.app._accept(row, self.clock)
            self.app._last_drive = dict(samples=4, target=[50, 0, 0])
            state = self.app.state()
            self.assertTrue(state["can_recover"])
            self.assertFalse(state["ready"])
            return dict(boot_id=str(BOOT), drive_epoch=state["drive_epoch"])

    def reboot(self, boot=BOOT + 1, mode=1):
        return (frame(0, boot=boot, mode=mode)
                + b"".join(frame(n, boot=boot) for n in range(1, 4))
                + health(boot))

    def test_recover_http_verified_idle(self):
        request = self.stalled()
        call = self.serve()
        body = json.dumps(request)
        route = "/api/recover"
        self.assertEqual(call(route, body, Origin="null")[0], 403)
        self.assertEqual(call(route)[0], 400)
        self.assertFalse(self.device.pulses)
        self.device.on_reset = lambda: self.device.rx.put(self.reboot())
        self.assertEqual(call(route, body)[0], 200)
        self.assertEqual(call(route, body)[0], 400)
        self.assertEqual(self.device.pulses, [True, False])
        state = self.app.state()
        self.assertFalse(state["recovering"] or state["can_recover"])
        self.assertTrue(state["ready"])
        self.assertEqual(state["identity"]["boot_id"], str(BOOT + 1))
        self.assertIsNone(state["last_drive"])
        with self.assertRaises(ValueError):
            self.app.drive(10, 0, 0, request["drive_epoch"])
        self.assertFalse(self.device.writes)
        archive, = self.app.out.glob("recovery-*/before.json")
        before = json.loads(archive.read_bytes())
        self.assertEqual(before["identity"]["boot_id"], BOOT)
        self.assertEqual(before["health"]["first_reason"], 8)
        self.assertEqual(before["last_drive"]["target"], [50, 0, 0])
        self.assertEqual(before["sample"]["raw_valid"], 15)

    def test_recovery_refuses_other_faults_or_stale_requests(self):
        args = self.stalled()
        for name, value in (("boot_id", BOOT), ("boot_id", str(BOOT + 1)),
                            ("drive_epoch", "old")):
            with self.assertRaises(ValueError):
                self.app.recover(**{**args, name: value})
        for field, invalid in (
                ("_adapter", {"usb": "1234:5678"}),
                ("_identity", {"mode": 0, "board": "other"}),
                ("_health", {"off_failures": 1, "driver_off_failures": 1,
                             "faults": 2, "timing_faults": 1, "missed": 1,
                             "first_reason": 7, "first_valid": 0,
                             "boot_id": BOOT + 1}),
                ("_sample", {"reason": 7, "write_failed_mask": 1,
                             "off_failed": True, "disabled": False,
                             "raw_valid": 14, "applied_ticks": [0, 0, 1, 0],
                             "permitted": True, "timing_failed": True})):
            for k, v in invalid.items():
                with self.subTest(k=k), patch.dict(getattr(self.app, field),
                                                   {k: v}):
                    self.assertFalse(self.app.state()["can_recover"])
                    with self.assertRaises(ValueError):
                        self.app.recover(**args)
        self.app.record(True)
        with self.assertRaises(ValueError):
            self.app.recover(**args)
        self.app.record(False)
        self.clock += .2
        with self.assertRaises(ValueError):
            self.app.recover(**args)
        self.assertFalse(self.device.writes or self.device.pulses)

    def test_recover_fails_if_not_persisted(self):
        request = self.stalled()
        with patch.object(recovery.os, "fsync", side_effect=OSError("disk")):
            with self.assertRaisesRegex(OSError, "归档失败"):
                self.app.recover(**request)
        self.assertFalse(self.device.pulses or self.device.writes)
        self.assertEqual(self.app.state()["sample"]["reason"], 8)
        self.assertNotEqual(self.app.state()["drive_epoch"],
                            request["drive_epoch"])

    def test_recovery_has_no_intermediate_permission(self):
        request = self.stalled()
        epochs = []

        def during_reset():
            state = self.app.state()
            self.assertTrue(state["recovering"])
            self.assertFalse(state["ready"] or state["can_recover"])
            epochs.append(state["drive_epoch"])
            self.assertNotEqual(epochs[-1], request["drive_epoch"])
            with self.assertRaises(ValueError):
                self.app.drive(10, 0, 0, epochs[-1])
            with self.assertRaises(ValueError):
                self.app.record(True)
            with self.assertRaises(ValueError):
                self.app.recover(**request)
            self.app.stop()
            # Ignore a previous boot's health frame already in flight.
            old = Decoder().feed(health(BOOT, stalled=True))[0]
            self.app._accept(old, self.clock)
            self.assertIsNone(self.app.state()["health"])
            self.device.rx.put(self.reboot())

        self.device.on_reset = during_reset
        self.app.recover(**request)
        self.assertNotEqual(self.app.state()["drive_epoch"], epochs[-1])
        self.assertEqual(self.device.pulses, [True, False])
        self.assertFalse(self.device.writes)

    def test_recovery_refuses_changed_adapter_or_active_lines(self):
        request = self.stalled()
        self.device.dtr = True
        with self.assertRaises(ValueError):
            self.app.recover(**request)
        self.device.dtr = False
        request["drive_epoch"] = self.app.state()["drive_epoch"]
        self.patch(link.capture, "ports", lambda: [])
        with self.assertRaises(ValueError):
            self.app.recover(**request)
        self.assertFalse(self.device.pulses or self.device.writes)

    def test_recovery_detects_motion_in_fault(self):
        request = self.stalled()
        self.app._sample["raw_counts"][0] = 1
        self.feed(5, stalled=True)
        with self.assertRaises(ValueError):
            self.app.recover(**request)
        self.assertFalse(self.device.pulses)

    def test_recover_incompatible_firmware(self):
        request = self.stalled()
        self.device.on_reset = lambda: self.device.rx.put(self.reboot(mode=0))
        with self.assertRaisesRegex(OSError, "固件不匹配"):
            self.app.recover(**request)
        self.assertTrue(self.device.closed)
        self.assertFalse(self.app.state()["ready"])
        self.assertFalse(self.device.writes)

    def test_recover_no_new_boot_no_retry(self):
        request = self.stalled()
        self.device.on_reset = lambda: self.device.rx.put(self.reboot(BOOT))
        self.patch(recovery, "TIMEOUT", .05)
        with self.assertRaisesRegex(OSError, "未确认新启动"):
            self.app.recover(**request)
        self.assertEqual(self.device.pulses, [True, False])
        self.assertTrue(self.device.closed)
        self.assertFalse(self.device.writes)


if __name__ == "__main__":
    unittest.main()
