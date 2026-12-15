"""Recognize original chassis reports and the *shape* of LAB L1 lines."""
import re

from . import MODE_IDS


LOG = re.compile(rb"([IEW]) \(([0-9]{1,10})\) ([\w.]+): (.*)")
PROJECT = re.compile(rb"Project name:\s+(fishbot_chassis|fishbot_v4)")
BOARD = re.compile(
    rb"4WD V2 fw=([!-~]+) sdk=([!-~]+) i2c=([01]) config=([0-9a-f]{64})")
SOURCE = re.compile(rb"source=([0-9a-f]{40}|unknown)")
MODE = re.compile(rb"mode=([a-z]+) commissioned=([01]) period_us=([0-9]{1,10})")
LAB = re.compile(rb"LAB L1 [0-9a-fA-F]{8}(?: -?[0-9]+){11}")
REPORT = (
    (b"chassis", "boot n fresh missed max_us stack heap_min largest"),
    (b"control", "state reason wheel commissioned write first_write "
                 "timing_faults"),
    (b"drive", "off_requested disabled off_failed off_failures "
               "hw_api_failures off_mask write_fail_mask"),
    (b"sensing", "imu kind sonar battery led_failed"),
    (b"timing", "observations p50_us p95_us p99_us overrun"),
    (b"timing", "wake_us sample_us compute_us commit_us copy_us"),
)
LIMITS = dict(boot=7, fresh=1, state=5, reason=13, wheel=4, commissioned=1,
              write=15, first_write=15, off_requested=1, disabled=1,
              off_failed=1, off_mask=15, write_fail_mask=15, imu=6, kind=2,
              sonar=6, battery=6, led_failed=1, observations=2**64 - 1)
LIMITS.update(dict.fromkeys("release start end prior done".split(), 2**64 - 1))


def _values(body, names):
    values = {}
    parts = body.split(b" ")
    if len(parts) != len(names.split()):
        raise ValueError("legacy_fields")
    for name, part in zip(names.split(), parts):
        key, _, value = part.partition(b"=")
        if (key != name.encode() or not re.fullmatch(rb"[0-9]{1,20}", value)
                or int(value) > LIMITS.get(name, 2**32 - 1)):
            raise ValueError("legacy_fields")
        values["imu_kind" if name == "kind" else name] = int(value)
    return values


class Legacy:
    """Hold at most five numeric report lines plus one startup identity."""

    def __init__(self):
        self.v4 = False
        self._info = {}
        self._reported = False
        self._complete = False
        self._leading = 0
        self._tick = self._cycle = None
        self._row = {}
        self._stage = 0

    def cancel(self):
        offset = self._row.get("report_offset")
        self._row = {}
        self._stage = 0
        return offset

    def identity_slot(self):
        # The first complete FB1 identity precedes the next six-line group.
        # An orphan control/timing line after it is an interior deletion.
        self._leading = None

    def conflicts(self, frame, first):
        """A complete unbound V1.0 report cannot inherit the next FB1 ID."""
        known_fw = self._info.get("fw")
        if self.v4 or (known_fw and known_fw.startswith("1.0.")):
            return True
        if first and self._complete and not known_fw:
            return True
        if frame["kind"] != "identity":
            return False
        mode = self._info.get("mode")
        if mode is not None and MODE_IDS[mode] != frame["mode"]:
            return True
        fields = ("git", "config", "fw", "sdk", "board", "period_us",
                  "commissioned")
        return any(self._info[k] != frame[k] for k in fields if k in self._info)

    def boundary(self, line, framed):
        """Detect reboot markers or a different source before consuming data."""
        active = framed or self._reported or self.v4 or self._info
        if line.startswith(b"LAB L1 "):
            if active and not self.v4 and LAB.fullmatch(line):
                return "source_change"
            return None
        if active and line.startswith((b"ESP-ROM:", b"rst:")):
            return "boot_change"
        match = LOG.fullmatch(line)
        if not match or not active:
            return None
        level, tick, tag, body = match.groups()
        if level != b"I":
            return None
        if ((tag == b"cpu_start" and body == b"Multicore app")
                or (tag == b"app_init" and body.startswith(b"Project name:"))
                or (tag == b"board" and BOARD.fullmatch(body)
                    and ("board" in self._info or self._reported or framed))):
            return "boot_change"
        if tag == b"board" and SOURCE.fullmatch(body):
            if framed or self._reported or "git" in self._info:
                return "identity_change"
        if tag == b"chassis" and MODE.fullmatch(body):
            if framed or self._reported or "mode" in self._info:
                return "identity_change"
        if tag == b"chassis" and body.startswith(b"boot="):
            if self.v4:
                return "source_change"
            n = re.match(rb"boot=[0-7] n=([0-9]{1,10}) ", body)
            if self._tick is not None and int(tick) < self._tick:
                return "clock_rollback"
            if n and self._cycle is not None and int(n[1]) < self._cycle:
                return "cycle_rollback"
        return None

    def _startup(self, tag, body, row):
        info = self._info
        if tag in (b"cpu_start", b"app_init", b"board"):
            self._leading = None
        if tag == b"app_init":
            if project := PROJECT.fullmatch(body):
                info["project"] = project[1].decode()
                self.v4 = info["project"] == "fishbot_v4"
            elif version := re.fullmatch(rb"App version:\s+([!-~]+)", body):
                info["fw"] = version[1].decode()
            elif sdk := re.fullmatch(rb"ESP-IDF:\s+([!-~]+)", body):
                info["sdk"] = sdk[1].decode()
                if self.v4:
                    row.update(kind="legacy_identity", device_id=None, **info)
        elif tag == b"board":
            if board := BOARD.fullmatch(body):
                fw, sdk, i2c, config = board.groups()
                if (info.get("fw", fw.decode()) != fw.decode()
                        or info.get("sdk", sdk.decode()) != sdk.decode()):
                    self._info = {}
                    raise ValueError("legacy_identity_conflict")
                info.update(board="4WD V2", fw=fw.decode(), sdk=sdk.decode(),
                            i2c=int(i2c), config=config.decode())
            elif source := SOURCE.fullmatch(body):
                info["git"] = source[1].decode()
            elif body.startswith((b"4WD V2 ", b"source=")):
                raise ValueError("legacy_identity_fields")
        elif tag == b"chassis" and body.startswith(b"mode="):
            mode = MODE.fullmatch(body)
            if not mode or not 0 < int(mode[3]) < 2**32:
                raise ValueError("legacy_identity_fields")
            name = mode[1].decode("ascii")
            if name not in MODE_IDS:
                raise ValueError("legacy_identity_fields")
            info.update(mode=name, commissioned=int(mode[2]),
                        period_us=int(mode[3]))
            if "git" in info and "config" in info:
                row.update(kind="legacy_identity", device_id=None, **info)
            else:
                row.update(quality=["incomplete_identity"])

    def _report(self, tag, body, row, offset, size):
        # Retain one record per physical line. The sixth line also carries
        # the complete report, its first timestamp and the enclosing span.
        for index, (expected, names) in enumerate(REPORT):
            if tag != expected:
                continue
            head, *tail = names.encode().split()
            if not body.startswith(head + b"="):
                if any(b" " + name + b"=" in body for name in tail):
                    self.cancel()
                    raise ValueError("legacy_fields")
                continue
            # A serial window can open between any two of the six messages.
            # Validate a contiguous leading suffix but never turn it into a
            # report. Missing or reordered lines after a header are errors.
            if self._leading is not None and index:
                if not self._leading or index == self._leading + 1:
                    self._leading = index if index < len(REPORT) - 1 else None
                    _values(body, names)
                    row.update(quality=["legacy_head"])
                    return
            self._leading = None
            if index != self._stage:
                self.cancel()
                if index:
                    raise ValueError("legacy_order")
                row.update(kind="error", code="legacy_incomplete",
                           quality=["legacy_incomplete"])
            try:
                values = _values(body, names)
            except ValueError:
                self.cancel()
                raise
            if not index:
                self._reported = True
                self._tick, self._cycle = row["device_log_ms"], values["n"]
                self._row.update(report_offset=offset, device_log_ms=self._tick)
            self._row.update(values)
            self._stage += 1
            if self._stage == len(REPORT):
                self._complete = True
                row.update(kind="legacy_report", **self._row)
                row["report_length"] = offset + size - row["report_offset"]
                self.cancel()
            break

    def consume(self, line, offset, size):
        if line.startswith(b"LAB L1"):
            if not LAB.fullmatch(line):
                raise ValueError("legacy_shape")
            self.v4 = True
            return dict(kind="legacy_v4")
        row = dict(kind="log")
        match = LOG.fullmatch(line)
        if not match:
            if not line.isascii():
                row["quality"] = ["non_ascii"]
            return row
        level, tick, tag, body = match.groups()
        row.update(level=level.decode(), tag=tag.decode(),
                   device_log_ms=int(tick))
        if level != b"I":
            row["quality"] = ["device_error" if level == b"E"
                              else "device_warning"]
            if tag == b"timing" and body.startswith(b"first="):
                names = "first wake release start end prior done"
                row.update(_values(body, names))
                row["quality"].append("first_fault")
            return row
        self._startup(tag, body, row)
        self._report(tag, body, row, offset, size)
        return row
