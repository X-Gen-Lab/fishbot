"""Exclusive serial session, bounded operator demand and FB1 telemetry."""

from collections import deque
from copy import deepcopy
import math
from pathlib import Path
import secrets
import struct
import threading
import time
import zlib

from ..telemetry import capture
from ..telemetry.archive import line
from ..telemetry.protocol import Decoder
from . import recovery


ARM, DRIVE, STOP = 1, 2, 3
IDLE, ARMED, RUN, STOPPING, FAULT = 1, 2, 3, 4, 5
STALLED = 8
HOLD_SECONDS = .150
COMMAND_TTL_US = 200000
ZERO = (0, 0, 0)
HEADER = struct.Struct("<4sQQIhhhBB")
BAUD = 115200
SLOT_US = 50000


def _wire_us(size):
    """Time for size bytes at 8N1, rounded up to whole microseconds."""
    return (size * 10_000_000 + BAUD - 1) // BAUD


# One sample and one response, plus a control release at the receiver.
ROUND_TRIP_US = _wire_us(323 + HEADER.size + 4)


def _busy_slot(old, row, period):
    """Auxiliary records can queue ahead of the sample on the same UART."""
    extra = row["offset"] - old["offset"] - old["length"]
    return _wire_us(extra) + ROUND_TRIP_US + period >= SLOT_US


def _arm_in_transit(old, row, elapsed, period):
    """Check a single IDLE reply against one serial round trip."""
    budget_us = ROUND_TRIP_US + period
    device_us = row["end"] - old["tx_us"]
    if device_us <= 0:
        return False
    # A buffered USB read can deliver the ARM source sample late. Bound
    # this case by the same host interval and one 20 Hz device slot.
    return (device_us <= budget_us or
            (row["cycle"] - old["cycle"] <= 5 and device_us <= SLOT_US
             and 0 <= elapsed <= budget_us / 1e6))


def packet(sample, op, target=ZERO):
    """Echo the original 64-bit device clock and boot ID, never browser data."""
    body = HEADER.pack(b"FBV1", sample["boot_id"], sample["end"],
                       sample["cycle"], *target, op, 0)
    return body + struct.pack("<I", zlib.crc32(body))


def selectable_ports():
    return [row["port"] for row in capture.ports()]


def _display(row):
    if row is None:
        return None
    # JavaScript numbers are not exact for a uint64 boot ID.
    return dict(row, boot_id=str(row["boot_id"]))


class Link:
    """Only the reader advances an active demand, once per fresh FB1 sample."""

    def __init__(self, out, imu_profile=None):
        self._imu_profile = imu_profile
        self.out = Path(out).expanduser().resolve()
        if self.out.is_relative_to(Path(__file__).resolve().parents[3]):
            raise ValueError("录制目录必须位于代码仓库之外")
        self._lock = threading.RLock()
        self._feedback = threading.Condition(self._lock)
        self._reset_boot = None
        self._adapter = None
        self._serial = self._worker = None
        self._closing = False
        self._file = self._last = None
        self._ports = []
        self._scan_error = ""
        self._scan_at = -math.inf
        self._written = 0
        self.port = self.error = ""
        self.seq = 0
        self._clear()

    def _clear(self):
        # The browser polls at 10 Hz. Keep all intervening 20 Hz endpoints,
        # including their original commands, for display and integration.
        self._recent = deque(maxlen=8)
        self._identity = self._sample = self._health = None
        self._off_error = False
        self._last_drive = None
        self._tracking = False
        self._sample_target = ZERO
        self._sample_at = -math.inf
        self._last_cycle = None
        self._quiet = None
        self._cancel()

    def _cancel(self):
        self._epoch = secrets.token_hex(16)
        self._target = ZERO
        self._phase = None
        self._command_deadline = None
        self._expiry = -math.inf

    def _connected(self):
        return self._serial is not None

    def _fault(self):
        counters = ("faults", "timing_faults", "driver_off_failures",
                    "off_failures")
        return self._health and any(self._health[k] for k in counters)

    def _ready(self, now):
        i, s = self._identity, self._sample
        if (not self._connected() or not i or not s or i["mode"] != 1
                or i["boot_id"] != s["boot_id"] or i["board"] != "4WD V2"
                or not i["device_id"] or i["git"] == "unknown"
                or i["period_us"] != 10000 or s["boot"] != 3 or not s["cycle"]
                or not s["fresh"] or not s["commit_valid"] or self._fault()
                or s["raw_valid"] != 15 or s["valid"] != 15 or s["off_failed"]
                or s["timing_failed"] or s["write_failed_mask"]
                or s["off_failed_mask"] or s["quality"]
                or now - self._sample_at >= HOLD_SECONDS):
            return False
        if s["state"] == IDLE:
            return bool(s["disabled"] and s["write_mask"] == 0
                        and not any(s["applied_ticks"])
                        and self._quiet is not None
                        and s["end"] - self._quiet >= 100000)
        return bool(self._target != ZERO and self._phase is not None
                    and s["state"] in (ARMED, RUN) and s["permitted"])

    def _write(self, op, target=ZERO):
        data = packet(self._sample, op, target)
        if self._serial.write(data) != len(data):
            raise OSError("串口写入不完整")

    def _observe_run(self, old, row):
        """Only confirmed RUN samples after our DRIVE and feedback checks."""
        d = self._last_drive
        if (row["disabled"] or row["write_mask"] != 15 or not row["odom_valid"]
                or any(abs(t) > 500 for t in row["applied_ticks"])):
            return
        d["samples"] += 1
        for i, ticks in enumerate(row["applied_ticks"]):
            d["peak_ticks"][i] = max(d["peak_ticks"][i], abs(ticks))
            # Raw uint32 equality detects changes across either wrap and
            # preserves excursions even if the final count returns to origin.
            if row["raw_counts"][i] != old["raw_counts"][i]:
                d["count_changed"][i] = True

    def _stop(self, reason="", force=False):
        active = self._target != ZERO
        self._cancel()
        if reason and active:
            self.error = reason
        if ((active or force) and self._connected() and self._sample
                and self._identity and self._identity["mode"] == 1
                and self._sample["boot_id"] == self._identity["boot_id"]):
            self._write(STOP)

    def _tick(self, now):
        if self._target != ZERO:
            if now >= self._expiry:
                self._stop("按压已超时，请松开后重新操作")
            elif not self._ready(now):
                self._stop("设备反馈失效，已撤销速度请求")

    def _accept(self, row, now):
        kind = row["kind"]
        if kind == "error":
            self._recent.clear()
            self._stop("串口帧异常，已撤销速度请求")
            self._sample = self._quiet = None
            return
        if kind not in ("identity", "sample", "health", "event"):
            return
        # A blocking read may have completed before the reset took the lock.
        if self._reset_boot is not None and row["boot_id"] == self._reset_boot:
            return
        ident = self._identity
        if ident and (row["segment"] != ident["segment"]
                      or row["boot_id"] != ident["boot_id"]):
            # No writes may cross a reboot, changed identity or clock reset.
            self._clear()
            self.error = "设备或启动标识变化，请重新确认"
        if row["quality"]:
            self._recent.clear()
            self._stop("串口数据中断，已撤销速度请求")
            self._sample = self._quiet = None
        if kind == "identity":
            self._identity = row
        elif kind == "health":
            self._health = row
            self._tick(now)
        elif kind == "event" and row["source"] == 1:
            self._off_error = True
            self._stop("驱动关断失败")
        elif kind == "sample":
            self.seq += 1
            self._sample_target = self._target
            old, received = self._sample, self._sample_at
            state = row["state"]
            check_off = state == FAULT or self._reset_boot is not None
            if (not old or state not in (IDLE, FAULT) or old["state"] != state
                    or (state == FAULT and (row["reason"] != STALLED
                                            or old["reason"] != STALLED))
                    or (check_off and (not recovery.output_off(row)
                                       or not recovery.output_off(old)))
                    or old["raw_counts"] != row["raw_counts"]
                    or now - self._sample_at >= HOLD_SECONDS):
                self._quiet = row["end"]
            self._sample, self._sample_at = row, now
            if old and (row["cycle"] <= old["cycle"] or
                        row["end"] <= old["end"]):
                self._recent.clear()
                self._stop("控制周期未递增")
                self._sample = self._quiet = None
                return
            # A bad non-sample frame can clear the batch without advancing
            # the sample number. Tell the UI where integration must restart.
            self._recent.append((self.seq, row, self._sample_target,
                                 not self._recent))
            if self._tracking and not row["quality"]:
                # STOP or a health record can cancel the host target before
                # the first terminal sample arrives. Keep its original cause.
                if state in (STOPPING, FAULT):
                    self._last_drive.update(state=state, reason=row["reason"],
                                            failed_wheel=row["failed_wheel"])
                    self._tracking = False
                elif self._target == ZERO and state == IDLE:
                    self._tracking = False
            if (state in (STOPPING, FAULT) and row["reason"] == STALLED
                    and not row["quality"]):
                self.error = "未检测到预期编码器进展，已撤销速度请求"
                if self._target != ZERO:
                    self._stop(self.error)
                return
            if self._target == ZERO:
                return
            if (self._phase == "arm_sent" and state == IDLE and old
                    and old["state"] == IDLE and row["reason"] == old["reason"]
                    and row["tx_us"] < self._command_deadline
                    and _arm_in_transit(old, row, now - received,
                                        self._identity["period_us"])):
                # One sample can have been taken before ARM was consumed.
                # Never retry ARM or advance either deadline on this sample.
                self._tick(now)
                if self._target != ZERO:
                    self._phase = "arm_pending"
                return
            waiting = self._phase in ("arm_sent", "arm_pending")
            if ((waiting or self._phase == "armed_seen") and state != ARMED
                    or self._phase == "running" and state != RUN
                    or self._phase == "drive_sent" and state == IDLE):
                self._stop("启动或运行状态异常，请松开后重新操作")
                return
            if (self._command_deadline is not None
                    and row["tx_us"] >= self._command_deadline):
                self._stop("设备端指令已超时，请松开后重新操作")
                return
            self._tick(now)
            if self._target == ZERO or self._last_cycle == row["cycle"]:
                return
            # Wait only before the first ARM. A deferred IDLE frame never
            # renews the operator's hold or retries a pending request.
            if self._phase is None:
                period = self._identity["period_us"]
                if (row.get("arm_deferred") or
                        (old and _busy_slot(old, row, period))):
                    return
            self._last_cycle = row["cycle"]
            if self._phase is None:
                self._write(ARM)
                self._last_drive = dict(
                    target=list(self._target), samples=0, peak_ticks=[0] * 4,
                    count_changed=[False] * 4, state=IDLE, reason=0,
                    failed_wheel=0)
                self._tracking = True
                self._phase = "arm_sent"
            elif waiting and not row.get("after_grant"):
                # A grant-cycle endpoint can predate the grant. Without
                # explicit proof, including on older firmware, wait once.
                self._phase = "armed_seen"
                self._last_drive["state"] = ARMED
                return
            else:
                if state == RUN:
                    self._observe_run(old, row)
                self._last_drive["state"] = state
                self._write(DRIVE, self._target)
                self._last_drive["target"] = list(self._target)
                self._phase = "running" if state == RUN else "drive_sent"
            self._command_deadline = row["end"] + COMMAND_TTL_US

    def _save(self, row):
        if self._file:
            if row["kind"] == "sample":
                row = dict(row, station_target=self._sample_target)
            data = line(row)
            if self._file.write(data) != len(data):
                raise OSError("录制写入不完整")
            self._written += len(data)

    def _read(self, device):
        decoder = Decoder()
        try:
            while True:
                # Drain queued bytes or wait for just one. A 20 Hz sample
                # already takes ~28 ms on the 115200 baud wire.
                block = device.read(min(512, device.in_waiting or 1))
                rows = decoder.feed(block) if block else ()
                with self._lock:
                    if self._serial is not device:
                        return
                    now = time.monotonic()
                    self._tick(now)
                    for row in rows:
                        self._accept(row, now)
                        self._save(row)
                    if rows and self._reset_boot is not None:
                        self._feedback.notify_all()
        except Exception as exc:
            with self._lock:
                if self._serial is device:
                    self.error = f"串口会话中断：{exc}"
                    self._close()

    def _close(self):
        device = self._serial
        try:
            self._stop()
        except OSError as exc:
            self.error = f"无法确认停车请求：{exc}"
        finally:
            self._serial = None
            self._adapter = None
            self._feedback.notify_all()
            self.port = ""
            self._clear()
            try:
                if device:
                    device.close()
            finally:
                self.record(False)

    def connect(self, port):
        matches = [p for p in capture.ports() if p["port"] == port]
        if not isinstance(port, str) or not port or len(matches) != 1:
            raise ValueError("请选择当前存在的串口")
        with self._lock:
            if self._closing:
                raise ValueError("上位机正在关闭")
            if self._connected() or self._reset_boot is not None:
                raise ValueError("请先断开当前串口")
            self._clear()
            self.error = ""
            device = capture._open(port)
            self._adapter = matches[0]
            self._serial, self.port = device, port
            try:
                device.timeout = .015
                device.write_timeout = .035
                self._worker = threading.Thread(
                    target=self._read, args=(device,), daemon=True)
                self._worker.start()
            except BaseException:
                self._close()
                raise

    def disconnect(self, closing=False):
        with self._lock:
            self._closing |= closing
            worker = self._worker
            self._worker = None
            self._close()
        if worker and worker.is_alive():
            worker.join(.25)

    def drive(self, vx, vy, wz, drive_epoch, *, received=None):
        with self._lock:
            now = time.monotonic()
            self._tick(now)
            if (drive_epoch != self._epoch or self._reset_boot is not None
                    or not self._ready(now)):
                raise ValueError("设备未就绪或操作已过期，请松开后重新操作")
            received = now if received is None else received
            if now - received >= HOLD_SECONDS:
                self._stop()
                raise ValueError("操作请求已过期")
            target = (vx, vy, wz)
            if (any(type(v) is not int or abs(v) > limit
                    for v, limit in zip(target, (311, 311, 1582)))
                    or vx * vx + vy * vy > 311 * 311):
                self._stop("速度请求越界")
                raise ValueError("速度请求越界")
            if target == ZERO:
                self._stop(force=True)
                return
            self.error = ""
            self._target = target
            self._expiry = received + HOLD_SECONDS

    def stop(self):
        with self._lock:
            self._stop(force=self._reset_boot is None)

    def _can_recover(self, now):
        """A stall invalidates odometry. Use raw counts for standstill."""
        i, h, s = self._identity, self._health, self._sample
        return bool(
            self._connected() and self._reset_boot is None and not self._closing
            and self._adapter and self._adapter.get("usb") == recovery.USB
            and self._file is None and self._target == ZERO
            and not self._off_error and self._quiet is not None
            and now - self._sample_at < HOLD_SECONDS
            and s and s["state"] == FAULT and s["reason"] == STALLED
            and s["end"] - self._quiet >= 100000
            and recovery.consistent(i, h, s)
            and h["faults"] == 1 and h["first_fault"]
            and h["first_reason"] == STALLED and h["first_valid"] == 15
            and 0 < h["first_cycle"] <= h["cycle"])

    def _restart_seen(self, device, prior):
        if self._serial is not device:
            raise OSError("复位期间串口已断开")
        i, h, s = self._identity, self._health, self._sample
        if not i or i["boot_id"] == prior["boot_id"]:
            return False
        if any(i[k] != prior[k] for k in recovery.PROFILE):
            raise OSError("复位后设备或固件不匹配")
        if self._fault() or self._off_error or (s and s["state"] == FAULT):
            raise OSError("复位后设备仍有故障")
        return (recovery.consistent(i, h, s) and not h["first_fault"]
                and s["state"] == IDLE and self._ready(time.monotonic()))

    def recover(self, drive_epoch, boot_id):
        """Archive first, pulse once, confirm a fresh boot or disconnect."""
        with self._feedback:
            if (drive_epoch != self._epoch
                    or not self._can_recover(time.monotonic())
                    or boot_id != str(self._identity["boot_id"])):
                raise ValueError("复位条件不满足或请求已过期")
            device, prior = self._serial, self._identity
            self._cancel()
            if (self._adapter not in capture.ports()
                    or device.dtr or device.rts):
                raise ValueError("串口适配器或复位线状态异常")
            try:
                recovery.archive(self.out, self._adapter, prior, self._health,
                                 self._sample, self._last_drive)
            except OSError as exc:
                raise OSError(f"故障归档失败，已取消复位：{exc}") from exc
            if not self._can_recover(time.monotonic()):
                raise ValueError("反馈已过期，已取消复位")
            self._reset_boot = prior["boot_id"]
            self._clear()
            self.error = ""
            try:
                recovery.pulse(device)
                if not self._feedback.wait_for(
                        lambda: self._restart_seen(device, prior),
                        recovery.TIMEOUT):
                    raise OSError("未确认新启动和静止反馈，已断开")
                self.error = ""
                self._cancel()
            except Exception as exc:
                self.error = f"复位未确认：{exc}"
                if self._serial is device:
                    self._close()
                raise OSError(self.error) from exc
            finally:
                self._reset_boot = None

    def state(self):
        if time.monotonic() >= self._scan_at:
            self._scan_at = time.monotonic() + 2
            try:
                self._ports = selectable_ports()
                self._scan_error = ""
            except (OSError, ValueError) as exc:
                self._ports = []
                self._scan_error = f"无法列出串口：{exc}"
        with self._lock:
            now = time.monotonic()
            self._tick(now)
            return dict(
                ports=self._ports, connected=self._connected(), port=self.port,
                identity=_display(self._identity),
                sample=_display(self._sample), health=_display(self._health),
                imu_profile=self._imu_profile,
                recent=[dict(seq=n, sample=_display(r), target=list(t), gap=g)
                        for n, r, t, g in self._recent],
                last_drive=deepcopy(self._last_drive),
                ready=self._reset_boot is None and self._ready(now),
                seq=self.seq, can_recover=self._can_recover(now),
                recovering=self._reset_boot is not None,
                error=self.error or self._scan_error,
                recording=self._file is not None, target=list(self._target),
                has_recording=bool(self._written), drive_epoch=self._epoch)

    def record(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("录制开关无效")
        with self._lock:
            if enabled and (not self._connected()
                            or self._reset_boot is not None):
                raise ValueError("请先连接设备")
            if enabled and not self._file:
                path = self.out / (time.strftime("%Y%m%d-%H%M%S")
                                   + "-" + secrets.token_hex(4))
                path.mkdir(parents=True)
                dest = path / "records.jsonl"
                self._file = dest.open("xb", buffering=0)
                self._last, self._written = dest, 0
                latest = (self._identity, self._health, self._sample)
                for row in sorted(filter(None, latest),
                                  key=lambda r: r["offset"]):
                    self._save(row)
            elif not enabled and self._file:
                self._file.close()
                self._file = None

    def export(self):
        with self._lock:
            if not self._last or not self._written:
                raise FileNotFoundError("尚无可导出的录制数据")
            return self._last.open("rb"), self._written
