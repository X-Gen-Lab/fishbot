"""Strict read-only FB1 decoding with bounded carry across chunk boundaries."""
import base64
import binascii
import math
import re
from struct import Struct
import zlib

from . import MODE_IDS
from .legacy import Legacy


PREFIX = b"@FB1 "
MAX_LINE = 1024  # Includes an optional CR but excludes LF.
HEADER = Struct("<BBHQIQ")
CRC = Struct("<I")
FLAGS = (
    "fresh", "commit_valid", "odom_valid", "imu_fused", "off_requested",
    "disabled", "off_failed", "timing_failed", "commissioned", "permitted",
    "physical_off_confirmed", "after_grant", "arm_deferred",
)


def _layout(fields):
    return tuple((key, Struct("<" + fmt))
                 for key, fmt in (spec.split(":") for spec in fields.split()))


PAYLOADS = {
    1: ("identity", _layout("""
        device_id:16s git:40s config:64s fw:12s sdk:24s board:12s
        period_us:I mode:B commissioned:B
    """)),
    2: ("sample", _layout("""
        cycle:I release:Q start:Q end:Q sample_us:Q previous:Q raw_counts:4I
        measured:4f commit_us:I wakes:I raw_valid:B valid:B boot:B state:B
        reason:B flags:H failed_wheel:B write_mask:B fault_write_mask:B
        off_failed_mask:B write_failed_mask:B applied_ticks:4h imu_us:Q
        sonar_us:Q battery_us:Q imu_seq:I sonar_seq:I battery_seq:I
        accel_raw:3h gyro_raw:3h adc_raw:i adc_mv:i echo_us:I accel:3f
        gyro:3f range_m:f unfiltered_v:f voltage_v:f sensor_valid:B
        echo_reason:B imu_status:B sonar_status:B battery_status:B
        imu_kind:B led_failed:B
    """)),
    3: ("health", _layout("""
        cycle:I missed:I worst_us:I observations:Q p50_us:I p95_us:I
        p99_us:I overrun:I wake_us:I span_us:I compute_us:I commit_peak_us:I
        copy_us:I off_failures:I driver_off_failures:I timing_faults:I
        faults:I events_dropped:I samples_dropped:I queue_peak:I stack:I
        service_stack:I diag_stack:I heap_min:I largest:I first_cycle:I
        first_wakes:I first_release:Q first_start:Q first_end:Q first_prior:Q
        first_done:Q cause:i cleanup:i watchdog:i first_counts:4I
        first_valid:B first_reason:B first_fault:B
    """)),
    4: ("event", _layout("""
        event_seq:I at_us:Q cycle:I source:B phase:B mask:B status:B error:i
        related_seq:I related_us:Q raw_counts:4I source_seq:I source_us:Q
        accel_raw:3h gyro_raw:3h adc_raw:i adc_mv:i echo_us:I echo_reason:B
    """)),
}


def _limits(data, **maximum):
    if any(data[key] > limit for key, limit in maximum.items()):
        raise ValueError("field_range")


def _identity(data):
    device = data["device_id"]
    data["device_id"] = device.hex() if any(device) else None
    for key in ("git", "config", "fw", "sdk", "board"):
        field = data[key].rstrip(b"\0")
        if not re.fullmatch(rb"[ -~]+", field):
            raise ValueError("identity_text")
        data[key] = field.decode("ascii")
    if (not re.fullmatch(r"[0-9a-f]{40}|unknown", data["git"])
            or not re.fullmatch(r"[0-9a-f]{64}", data["config"])
            or not data["period_us"]):
        raise ValueError("identity_fields")
    if data["mode"] not in MODE_IDS.values():
        raise ValueError("field_range")
    _limits(data, commissioned=1)


def _sample(data):
    _limits(data, raw_valid=15, valid=15, boot=7, state=5, reason=13,
            flags=(1 << len(FLAGS)) - 1, failed_wheel=4, write_mask=15,
            fault_write_mask=15, off_failed_mask=15, write_failed_mask=15,
            sensor_valid=31, echo_reason=11, imu_status=6, sonar_status=6,
            battery_status=6, imu_kind=2, led_failed=1)
    for bit, key in enumerate(FLAGS):
        data[key] = bool(data["flags"] & (1 << bit))
    if data["after_grant"] and not (
            data["fresh"] and data["permitted"] and data["state"] == 2):
        raise ValueError("field_range")
    if data["arm_deferred"] and not (
            data["boot"] == 3 and data["state"] == 1 and data["fresh"]
            and data["disabled"] and data["off_requested"]
            and not data["permitted"] and not data["commissioned"]
            and data["raw_valid"] == data["valid"] == 15
            and not data["write_mask"] and not any(data["applied_ticks"])):
        raise ValueError("field_range")
    for key in ("measured", "accel", "gyro"):
        if not all(map(math.isfinite, data[key])):
            raise ValueError("non_finite")
    # Firmware uses NaN for unavailable sonar and ADC conversions. Preserve
    # the original status and validity bits and emit standards-compliant JSON.
    absent = {
        "range_m": data["sonar_status"] != 0,
        "voltage_v": data["battery_status"] != 0,
        "unfiltered_v": (data["battery_status"] != 0
                         and not data["sensor_valid"] & 16),
    }
    for key, unavailable in absent.items():
        if unavailable and math.isnan(data[key]):
            data[key] = None
        elif not math.isfinite(data[key]):
            raise ValueError("non_finite")


def _event(data):
    source = data["source"]
    if not data["event_seq"] or not 1 <= source <= 7:
        raise ValueError("event_source")
    # No stale values from another source, especially no unrelated off
    # recovery link. A valid link can point into a known or unknown gap.
    allowed = {
        "cycle phase": (1, 2, 3), "status": (3, 4, 5, 6, 7),
        "error": (1, 3), "related_seq related_us": (2,),
        "source_seq source_us": (3, 4, 5, 6), "raw_counts": (3,),
        "accel_raw gyro_raw": (4,), "echo_us echo_reason": (5,),
        "adc_raw adc_mv": (6,),
    }
    for keys, sources in allowed.items():
        if source not in sources:
            for key in keys.split():
                value = data[key]
                if isinstance(value, list):
                    value = any(value)
                if value:
                    raise ValueError("event_fields")
    if source in (1, 2):
        if not 1 <= data["phase"] <= 9:
            raise ValueError("off_phase")
        _limits(data, mask=15)
        if source == 1 and not (data["mask"] and data["error"]):
            raise ValueError("off_failure")
        if source == 2 and (data["mask"] or
                            not 0 < data["related_seq"] < data["event_seq"]):
            raise ValueError("off_recovery")
    elif source == 3:
        if not 0 <= data["error"] <= 3:
            raise ValueError("control_flags")
        _limits(data, phase=5, mask=15, status=13)
    elif 4 <= source <= 6:
        _limits(data, mask=31, status=6)
    else:
        _limits(data, mask=0, status=1)
    _limits(data, echo_reason=11)


def decode_line(line: bytes) -> dict:
    """Decode one complete FB1 line without CR/LF. Raise ValueError on error."""
    if len(line) > MAX_LINE:
        raise ValueError("line_too_long")
    if not line.startswith(PREFIX):
        raise ValueError("bad_prefix")
    encoded = line[len(PREFIX):]
    try:
        raw = base64.b64decode(encoded, validate=True)
    except binascii.Error:
        raise ValueError("bad_base64") from None
    if base64.b64encode(raw) != encoded:
        raise ValueError("bad_base64")
    if len(raw) < HEADER.size + CRC.size:
        raise ValueError("short_frame")
    version, kind, size, boot, sequence, stamp = HEADER.unpack_from(raw)
    if len(raw) != HEADER.size + size + CRC.size:
        raise ValueError("frame_length")
    crc, = CRC.unpack_from(raw, len(raw) - CRC.size)
    if zlib.crc32(raw[:-CRC.size]) != crc:
        raise ValueError("bad_crc")
    if version != 1:
        raise ValueError("unknown_version")
    if kind not in PAYLOADS:
        raise ValueError("unknown_kind")
    if not boot:
        raise ValueError("invalid_boot_id")
    name, fields = PAYLOADS[kind]
    if size != sum(field.size for _, field in fields):
        raise ValueError("payload_length")
    data = dict(kind=name, version=version, payload_length=size, boot_id=boot,
                frame_seq=sequence, tx_us=stamp, crc32=crc)
    pos = HEADER.size
    for key, field in fields:
        values = field.unpack_from(raw, pos)
        data[key] = values[0] if len(values) == 1 else list(values)
        pos += field.size
    if name == "identity":
        _identity(data)
    elif name == "sample":
        _sample(data)
    elif name == "health":
        _limits(data, first_valid=15, first_reason=13, first_fault=1)
    else:
        _event(data)
    return data


def _error(code):
    return dict(kind="error", code=code, quality=[code])


class Decoder:
    """One raw file. All offsets count bytes, including CR/LF and bad input."""

    def __init__(self):
        self._offset = self._length = self._segment = 0
        self._carry = bytearray()
        self._opening = True
        self._reset()

    def _reset(self):
        self._legacy = Legacy()
        self._boot = self._identity = self._seq = self._tx = None

    def _next_segment(self):
        self._segment += 1
        self._reset()

    def _frame(self, row):
        identity = None
        quality = []
        if row["kind"] == "identity":
            identity = tuple(row[key] for key, _ in PAYLOADS[1][1])
            if row["device_id"] is None:
                quality.append("unknown_device")
            if row["git"] == "unknown":
                quality.append("unknown_git")
        boot, seq, tx = row["boot_id"], row["frame_seq"], row["tx_us"]
        change = None
        gap = 0
        if self._legacy.conflicts(row, self._boot is None):
            change = "source_change"
        elif self._boot is not None and self._boot != boot:
            change = "boot_change"
        elif (identity is not None and self._identity is not None
              and identity != self._identity):
            change = "identity_change"
        elif self._seq is not None:
            delta = (seq - self._seq) & 0xffffffff
            if not delta or delta >= 0x80000000:
                err = _error("out_of_order" if delta else "duplicate")
                err.update(boot_id=boot, frame_seq=seq, tx_us=tx)
                return err
            if tx < self._tx:
                change = "clock_rollback"
            elif delta > 1:
                gap = delta - 1
                quality.append("frame_gap")
                row["gap_start_us"] = self._tx
        if change:
            self._next_segment()
            quality.append(change)
        self._boot, self._seq, self._tx = boot, seq, tx
        if identity is not None:
            self._identity = identity
            self._legacy.identity_slot()
        row.update(frame_gap=gap, quality=quality)
        return row

    def _line(self, line):
        if line.startswith(b"@FB"):
            return self._frame(decode_line(line))
        if PREFIX in line:
            raise ValueError("interleaved_frame")
        change = self._legacy.boundary(line, self._boot is not None)
        if change:
            self._next_segment()
        row = self._legacy.consume(line, self._offset, self._length)
        if self._opening and row["kind"] == "log" and (
                not line.isascii() or re.fullmatch(
                    rb"(?:(?:FB1|B1|1)? )?[A-Za-z0-9+/]{8,}={0,2}", line)):
            row.setdefault("quality", []).append("partial_head")
        if change:
            row.setdefault("quality", []).append(change)
        return row

    def _emit(self, truncated=False):
        legacy = self._legacy
        rows = []
        content_length = self._length if truncated else self._length - 1
        if content_length > MAX_LINE:
            row = _error("line_too_long")
        elif truncated:
            row = _error("truncated")
        else:
            try:
                row = self._line(bytes(self._carry).removesuffix(b"\r"))
            except ValueError as error:
                row = _error(str(error))
        if legacy is not self._legacy:
            start = legacy.cancel()
            if start is not None:
                cut = _error("legacy_incomplete")
                cut.update(segment=self._segment - 1, offset=self._offset,
                           length=0, report_offset=start,
                           report_length=self._offset - start)
                rows.append(cut)
        row.setdefault("quality", [])
        row.update(offset=self._offset, length=self._length,
                   segment=self._segment)
        self._offset += self._length
        self._length = 0
        self._carry.clear()
        self._opening = False
        rows.append(row)
        return rows

    def feed(self, chunk: bytes) -> list[dict]:
        """Buffer only one bounded partial line. Discard overflow up to LF."""
        rows = []
        pos = 0
        while pos < len(chunk):
            stop = chunk.find(b"\n", pos)
            end = len(chunk) if stop < 0 else stop
            self._length += end - pos
            if self._length <= MAX_LINE:
                self._carry.extend(chunk[pos:end])
            if stop < 0:
                break
            self._length += 1
            rows.extend(self._emit())
            pos = stop + 1
        return rows

    def finish(self) -> list[dict]:
        """Mark a missing final LF or incomplete legacy group explicitly."""
        rows = self._emit(truncated=True) if self._length else []
        start = self._legacy.cancel()
        if start is not None:
            rows.append(dict(kind="log", quality=["legacy_tail"],
                             segment=self._segment, offset=self._offset,
                             length=0, report_offset=start,
                             report_length=self._offset - start))
        return rows

    def disconnect(self) -> list[dict]:
        """Seal the old input and preserve absolute offsets on reconnection."""
        rows = self.finish()
        self._next_segment()
        self._opening = True
        return rows
