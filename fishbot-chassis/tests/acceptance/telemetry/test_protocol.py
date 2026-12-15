"""No device required. Exercise decoding, transport loss and source changes."""
import base64
import json
import struct
import unittest

from check_vectors import BOOT, U32, envelope, vectors
from tools.telemetry.protocol import Decoder, MAX_LINE, decode_line


GOLDEN = tuple(vectors())
LINES = tuple(line for line, _ in GOLDEN)
ID, SAMPLE, HEALTH, EVENT = LINES[:4]
TEXT = (
    b"I (1) board: 4WD V2 fw=1.0.0 sdk=v6.1.1 i2c=1 config="
    + b"a" * 64 + b"\nI (2) board: source=" + b"b" * 40 +
    b"\nI (3) chassis: mode=observe commissioned=0 period_us=10000\n"
)
REPORT = (
    b"I (600) chassis: boot=3 n=60 fresh=1 missed=0 max_us=100 "
    b"stack=100 heap_min=100 largest=100\n"
    b"I (650) control: state=1 reason=0 wheel=0 commissioned=0 write=0 "
    b"first_write=0 timing_faults=0\n"
    b"I (700) drive: off_requested=1 disabled=1 off_failed=0 "
    b"off_failures=0 hw_api_failures=0 off_mask=0 write_fail_mask=0\n"
    b"I (750) sensing: imu=0 kind=1 sonar=0 battery=0 led_failed=0\n"
    b"I (850) timing: observations=60 p50_us=100 p95_us=100 p99_us=200 "
    b"overrun=0\n"
    b"I (950) timing: wake_us=55 sample_us=40 compute_us=20 "
    b"commit_us=15 copy_us=10\n"
)
LAB = b"LAB L1 1234abcd 1 2 3 -4 5 6 7 8 9 10 11\n"


def payload(line):
    return bytearray(base64.b64decode(line[5:])[24:-4])


def decode(raw, step=65536):
    decoder = Decoder()
    rows = []
    for pos in range(0, len(raw), step):
        rows.extend(decoder.feed(raw[pos:pos + step]))
    rows.extend(decoder.finish())
    return rows


def stream(*lines):
    return b"\n".join(lines) + b"\n"


class FrameTest(unittest.TestCase):
    def test_four_types_normal_boundary_and_corruption(self):
        for line, expected in GOLDEN:
            with self.subTest(frame=expected["frame_seq"]):
                row = decode_line(line)
                self.assertEqual(row, expected)
                json.dumps(row, allow_nan=False)
                for where in (4, 24, -1):
                    damaged = bytearray(base64.b64decode(line[5:]))
                    damaged[where] ^= 1
                    with self.assertRaisesRegex(ValueError, "^bad_crc$"):
                        decode_line(b"@FB1 " + base64.b64encode(damaged))

    def test_invalid_envelope_recovers(self):
        identity = payload(ID)
        # Only the final two significant bits matter here. A different
        # spelling that decodes to the same bytes must still be rejected.
        self.assertTrue(ID.endswith(b"Q=="))
        noncanonical = ID[:-3] + b"R=="
        self.assertEqual(base64.b64decode(ID[5:]),
                         base64.b64decode(noncanonical[5:]))
        cases = (
            (b"@FB2 abc", "bad_prefix"), (b"@FB1 **", "bad_base64"),
            (noncanonical, "bad_base64"), (b"@FB1 AA==", "short_frame"),
            (envelope(1, identity, size=1), "frame_length"),
            (envelope(1, identity[:-1]), "payload_length"),
            (envelope(1, identity, boot=0), "invalid_boot_id"),
            (envelope(0, identity), "unknown_kind"),
            (envelope(1, identity, version=2), "unknown_version"),
            (b"noise" + ID, "interleaved_frame"),
            (b"@FB1 " + b"A" * MAX_LINE, "line_too_long"),
        )
        for line, code in cases:
            with self.subTest(code=code):
                error, row = decode(stream(line, ID), step=1)
                self.assertEqual((error["kind"], error["code"]),
                                 ("error", code))
                self.assertEqual((row["kind"], row["offset"]),
                                 ("identity", len(line) + 1))

    def test_field_validation_even_with_good_crc(self):
        cases = (
            (ID, 16, "B", 0, "identity_text"),
            (ID, 16, "B", ord("z"), "identity_fields"),
            (ID, 172, "B", 2, "field_range"),
            (ID, 172, "B", 255, "field_range"),
            (ID, 173, "B", 2, "field_range"),
            (SAMPLE, 60, "f", float("nan"), "non_finite"),
            (SAMPLE, 188, "f", float("nan"), "non_finite"),
            (SAMPLE, 192, "f", float("inf"), "non_finite"),
            (SAMPLE, 196, "f", float("-inf"), "non_finite"),
            (SAMPLE, 84, "B", 16, "field_range"),
            (SAMPLE, 89, "H", 2048, "field_range"),
            (SAMPLE, 89, "H", 4096, "field_range"),
            (SAMPLE, 89, "H", 8192, "field_range"),
            (SAMPLE, 201, "B", 12, "field_range"),
            (HEALTH, 182, "B", 2, "field_range"),
            (EVENT, 0, "I", 0, "event_source"),
            (EVENT, 16, "B", 8, "event_source"),
            (EVENT, 17, "B", 10, "off_phase"),
            (EVENT, 18, "B", 0, "off_failure"),
            (EVENT, 20, "i", 0, "off_failure"),
            (EVENT, 36, "I", 1, "event_fields"),
            (LINES[7], 18, "B", 1, "off_recovery"),
            (LINES[7], 24, "I", 2, "off_recovery"),
        )
        for line, offset, fmt, value, code in cases:
            with self.subTest(offset=offset, value=value):
                raw = payload(line)
                struct.pack_into("<" + fmt, raw, offset, value)
                kind = LINES.index(line) % 4 + 1
                with self.assertRaisesRegex(ValueError, f"^{code}$"):
                    decode_line(envelope(kind, raw))

    def test_after_grant_requires_fresh_permitted_armed_sample(self):
        raw = payload(SAMPLE)
        raw[87] = 2
        flags = 55 | (1 << 9) | (1 << 11)
        struct.pack_into("<H", raw, 89, flags)
        self.assertTrue(decode_line(envelope(2, raw))["after_grant"])
        for state, invalid in ((1, flags), (3, flags), (2, flags ^ 1),
                               (2, flags ^ (1 << 9))):
            with self.subTest(state=state, flags=invalid):
                raw[87] = state
                struct.pack_into("<H", raw, 89, invalid)
                with self.assertRaisesRegex(ValueError, "^field_range$"):
                    decode_line(envelope(2, raw))

    def test_arm_deferred_requires_idle_feedback(self):
        raw = payload(SAMPLE)
        flags = 55 | (1 << 12)
        struct.pack_into("<H", raw, 89, flags)
        self.assertTrue(decode_line(envelope(2, raw))["arm_deferred"])
        for offset, value in ((84, 14), (85, 0), (86, 2), (87, 2),
                              (89, flags ^ 1), (89, flags ^ (1 << 4)),
                              (89, flags ^ (1 << 5)), (89, flags | (1 << 8)),
                              (89, flags | (1 << 9)), (92, 1), (96, 1)):
            with self.subTest(offset=offset, value=value):
                broken = raw.copy()
                fmt = "<H" if offset == 89 else "<B"
                struct.pack_into(fmt, broken, offset, value)
                with self.assertRaisesRegex(ValueError, "^field_range$"):
                    decode_line(envelope(2, broken))

    def test_control_and_sensor_events(self):
        for source in range(3, 8):
            raw = bytearray(89)
            struct.pack_into("<IQ", raw, 0, 42, 1000)
            raw[16] = source
            if source == 3:
                struct.pack_into("<3Bi", raw, 17, 5, 13, 7, 3)
                struct.pack_into("<4I", raw, 36, U32, 0, 1, 2)
            elif source == 4:
                struct.pack_into("<6h", raw, 64, -123, 0, 1, 2, 3, 4)
            elif source == 5:
                struct.pack_into("<IB", raw, 84, 301, 6)
            elif source == 6:
                struct.pack_into("<ii", raw, 76, 500, 378)
            else:
                raw[19] = 1
            if source != 7:
                struct.pack_into("<IQ", raw, 52, 3, 750)
            row = decode_line(envelope(4, raw))
            self.assertEqual(row["source"], source)
            if source == 3:
                self.assertEqual((row["source_seq"], row["source_us"],
                                  row["error"]), (3, 750, 3))
                raw[20] = 4
                with self.assertRaisesRegex(ValueError, "control_flags"):
                    decode_line(envelope(4, raw))


class StreamTest(unittest.TestCase):
    def test_mode_change_starts_new_segment(self):
        data = payload(ID)
        data[172] = 1
        serial = envelope(1, data, 2, 2_000_000)
        rows = decode(stream(ID, serial), step=1)
        self.assertEqual([r["mode"] for r in rows], [0, 1])
        self.assertEqual([r["segment"] for r in rows], [0, 1])
        self.assertEqual(rows[1]["quality"], ["identity_change"])

    def test_chunk_invariance_and_offsets(self):
        raw = (b"\xffnoise\r\n" + ID + b"\r\n\n" + stream(SAMPLE, b"@FB1 !")
               + REPORT + stream(EVENT) + HEALTH)
        rows = decode(raw)
        for step in (1, 2, 3, 17, 512, len(raw) - 1):
            self.assertEqual(rows, decode(raw, step))
        pos = 0
        for row in rows:
            self.assertEqual(row["offset"], pos)
            pos += row["length"]
        self.assertEqual(pos, len(raw))
        self.assertIn("partial_head", rows[0]["quality"])
        self.assertEqual(rows[1]["length"], len(ID) + 2)
        self.assertEqual(rows[-2]["frame_gap"], 1)
        self.assertEqual(rows[-2]["gap_start_us"], 2_000_000)
        self.assertEqual(rows[-1]["code"], "truncated")

    def test_recovery_at_line_limit(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(b"x" * MAX_LINE), [])
        self.assertEqual(decoder.feed(b"\n")[0]["kind"], "log")
        for _ in range(512):
            self.assertEqual(decoder.feed(b"x" * 4096), [])
        error, restored = decoder.feed(b"\n" + stream(ID))
        self.assertEqual(error["code"], "line_too_long")
        self.assertEqual(error["length"], 512 * 4096 + 1)
        self.assertEqual(restored["kind"], "identity")
        self.assertFalse(decoder.finish())

    def test_partial_open_does_not_hide_bad_frame(self):
        for raw in (ID[1:], ID[3:], ID[10:], b"\xfe\xff"):
            head, row = decode(stream(raw, ID))
            self.assertIn("partial_head", head["quality"])
            self.assertEqual(row["kind"], "identity")
        self.assertEqual(decode(stream(ID[:-5]))[0]["kind"], "error")

    def test_wrap_gap_and_rejected_sequences(self):
        rows = decode(stream(*(envelope(2, payload(SAMPLE), seq, tx)
                               for tx, seq in enumerate((U32, 0, 3, 3, 2, 4)))))
        self.assertEqual([r.get("frame_gap") for r in rows],
                         [0, 0, 2, None, None, 0])
        self.assertEqual([r["code"] for r in rows if r["kind"] == "error"],
                         ["duplicate", "out_of_order"])
        self.assertEqual(rows[2]["quality"], ["frame_gap"])
        self.assertNotIn("cycle", rows[3])

    def test_clock_boot_identity_and_disconnect(self):
        decoder = Decoder()
        raw = stream(ID, LINES[4], envelope(2, payload(SAMPLE), 6, 1),
                     envelope(2, payload(SAMPLE), 1, 1, boot=BOOT + 1))
        rows = decoder.feed(raw + b"@FB")
        self.assertEqual([r["segment"] for r in rows], [0, 1, 2, 3])
        self.assertEqual(rows[1]["quality"],
                         ["unknown_device", "identity_change"])
        self.assertEqual(rows[2]["quality"], ["clock_rollback"])
        self.assertEqual(rows[3]["quality"], ["boot_change"])
        self.assertEqual(decoder.disconnect()[0]["code"], "truncated")
        row, = decoder.feed(stream(ID))
        self.assertEqual(row["offset"], len(raw) + 3)
        self.assertEqual(row["segment"], 4)
        self.assertEqual(row["frame_gap"], 0)


class LegacyTest(unittest.TestCase):
    def test_startup_mode_must_match_frame(self):
        actual = GOLDEN[0][1]
        text = (TEXT.replace(b"1.0.0", b"1.1.0")
                .replace(b"a" * 64, actual["config"].encode())
                .replace(b"b" * 40, actual["git"].encode()))
        serial_text = text.replace(b"mode=observe", b"mode=serial")
        data = payload(ID)
        data[172] = 1
        serial = envelope(1, data)
        for label, startup, frame, other in (
                ("observe", text, ID, serial),
                ("serial", serial_text, serial, ID)):
            with self.subTest(mode=label):
                rows = decode(startup + stream(frame), step=1)
                self.assertEqual(rows[-2]["mode"], label)
                self.assertEqual(rows[-1]["segment"], 0)
                changed = decode(startup + stream(other))[-1]
                self.assertEqual(changed["segment"], 1)
                self.assertIn("source_change", changed["quality"])
                mode_line = startup.splitlines(keepends=True)[-1]
                late = decode(stream(other) + mode_line)[-1]
                self.assertEqual(late["segment"], 1)
                self.assertIn("identity_change", late["quality"])
        bad = decode(text.replace(b"mode=observe", b"mode=unknown"))
        self.assertEqual(bad[-1]["code"], "legacy_identity_fields")

    def test_text_has_no_invented_raw_measurements(self):
        rows = decode(TEXT + REPORT)
        info, row = rows[2], rows[-1]
        self.assertEqual(info["kind"], "legacy_identity")
        self.assertEqual(info["git"], "b" * 40)
        self.assertIsNone(info["device_id"])
        self.assertEqual(row["kind"], "legacy_report")
        self.assertEqual((row["report_offset"], row["report_length"]),
                         (len(TEXT), len(REPORT)))
        self.assertEqual((row["imu_kind"], row["p99_us"]), (1, 200))
        self.assertNotIn("raw_counts", row)
        self.assertNotIn("tx_us", row)

    def test_legacy_edges_and_interior_loss(self):
        lines = REPORT.splitlines(keepends=True)
        for cut in range(1, 6):
            raw = b"".join(lines[cut:]) + stream(ID, SAMPLE)
            rows = decode(raw + b"".join(lines[:cut]))
            self.assertEqual(rows[0]["quality"], ["legacy_head"])
            self.assertEqual(rows[-1]["quality"], ["legacy_tail"])
            self.assertFalse(any(r["kind"] == "error" for r in rows))
            broken = b"".join(lines[:cut] + lines[cut + 1:])
            rows = decode(REPORT + broken + REPORT)
            self.assertEqual(sum(r["kind"] == "legacy_report" for r in rows), 2)
            self.assertTrue(any(r["kind"] == "error" for r in rows))
        bad = lines[1].replace(b"wheel=0", b"wheel=9")
        self.assertEqual(decode(bad)[0]["code"], "legacy_fields")
        self.assertEqual(decode(lines[0][:-1])[0]["code"], "truncated")
        tail = REPORT.replace(b"wake_us=", b"wke_us=")
        self.assertEqual(decode(tail)[-1]["code"], "legacy_fields")
        interior = decode(stream(ID, SAMPLE) + b"".join(lines[1:]))
        self.assertEqual(interior[2]["code"], "legacy_order")

    def test_fault_uses_64_bit_timestamps(self):
        row = (b"E (5000001) timing: first=500000 wake=1 release=5000000000 "
               b"start=5000000100 end=5000000200 prior=4999990200 done=")
        good, = decode(row + b"18446744073709551615\n")
        self.assertEqual(good["done"], 2**64 - 1)
        self.assertIn("first_fault", good["quality"])
        bad, = decode(row + b"18446744073709551616\n")
        self.assertEqual(bad["code"], "legacy_fields")

    def test_sources_cannot_share_ambiguous_segments(self):
        for old in (TEXT + REPORT, REPORT, LAB):
            rows = decode(old + stream(ID, SAMPLE))
            self.assertEqual(rows[-3]["segment"], 0)
            self.assertEqual(rows[-2]["segment"], 1)
            self.assertIn("source_change", rows[-2]["quality"])
        actual = GOLDEN[0][1]
        current = (TEXT.replace(b"1.0.0", b"1.1.0")
                   .replace(b"a" * 64, actual["config"].encode())
                   .replace(b"b" * 40, actual["git"].encode()))
        rows = decode(current + REPORT + stream(ID, SAMPLE) + REPORT)
        self.assertTrue(all(not r["segment"] for r in rows))
        self.assertEqual(decode(stream(ID) + LAB)[-1]["segment"], 1)
        self.assertEqual(decode(REPORT + TEXT)[-1]["segment"], 1)
        boot, = decode(b"I (85) app_init: Project name: fishbot_chassis\n")
        self.assertEqual(boot["segment"], 0)
        self.assertEqual(decode(REPORT + REPORT.replace(b"(600)", b"(1)"))
                         [-1]["segment"], 1)

    def test_lab_shape_only(self):
        raw = (b"I (95) app_init: Project name: fishbot_v4\n"
               b"I (99) app_init: App version: 4.0.0\n"
               b"I (103) app_init: ESP-IDF: v5.5.6\n" + LAB)
        rows = decode(raw, step=1)
        self.assertEqual(rows[-2]["project"], "fishbot_v4")
        self.assertEqual(rows[-1]["kind"], "legacy_v4")
        self.assertNotIn("adc_mv", rows[-1])
        self.assertEqual(decode(LAB.replace(b" 11", b""))[0]["code"],
                         "legacy_shape")


if __name__ == "__main__":
    unittest.main()
