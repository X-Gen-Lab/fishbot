"""Production control, publication and FB1 output through Host CLI and CSV."""
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile


if not __debug__:
    raise RuntimeError("Telemetry regression requires enabled assertions")

ROOT = Path(__file__).resolve().parents[3]
CLI = [sys.executable, "-B", "-m", "tools.telemetry"]
IDLE, FAULT = 1, 5
TIMING, BAD_SAMPLE, OFF_FAILED = 6, 7, 11
OFF_ERROR, RECOVERY, CONTROL, IMU, SONAR, BATTERY = 1, 2, 3, 4, 5, 6
EXPORTS = ("frames", "encoder", "timing", "imu", "sonar", "battery",
           "health", "faults")


def host(*args, data=b"", expected=0):
    result = subprocess.run([*CLI, *args], cwd=ROOT, input=data,
                            capture_output=True, timeout=10)
    assert result.returncode == expected, (
        args, expected, result.returncode, result.stdout, result.stderr)


def rows(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f, strict=True))


class Trace:
    """Use the CLI as an external consumer, including for incomplete data."""

    def __init__(self, work, raw, reason=None):
        self.work = work
        capture = work / "capture"
        replay = work / "replay"
        expected = int(bool(reason))
        host("capture", "--input", "-", "--origin", "mock", "--out", capture,
             data=raw, expected=expected)
        assert (capture / "raw.bin").read_bytes() == raw
        host("replay", capture, "--chunk-size", "1", "--out", replay,
             expected=expected)
        for out in (capture, replay):
            manifest = json.loads((out / "manifest.json").read_bytes())
            assert manifest["complete"] == (not reason), manifest["reasons"]
            assert len(manifest["segments"]) == 1
            assert manifest["origin"] == "mock"
            assert manifest["source"] == "stdin"
            assert manifest["reasons"] == ([reason] if reason else [])
        for name in ("records.jsonl", "metrics.json", "quality.json",
                     *(f"{key}.csv" for key in EXPORTS)):
            original = (capture / name).read_bytes()
            repeated = (replay / name).read_bytes()
            if original != repeated:
                pairs = enumerate(zip(original, repeated))
                first = next((i for i, (a, b) in pairs if a != b),
                             min(len(original), len(repeated)))
                raise AssertionError(
                    f"{name} changed at byte {first}: "
                    f"{original[first:first + 48]!r} != "
                    f"{repeated[first:first + 48]!r}")
        self.records = [json.loads(line) for line in
                        (replay / "records.jsonl").read_bytes().splitlines()]
        self.samples = self.kind("sample")
        self.health = self.kind("health")
        self.events = self.kind("event")
        metrics = json.loads((replay / "metrics.json").read_bytes())
        self.metrics, = metrics["segments"]
        self.csv = {key: rows(replay / f"{key}.csv") for key in EXPORTS}
        self.encoder = self.csv["encoder"]
        self.verify(raw, reason)

    def kind(self, name):
        return [r for r in self.records if r["kind"] == name]

    def verify(self, raw, reason):
        identity = self.records[0]
        assert identity["kind"] == "identity" and identity["frame_seq"] == 1
        assert identity["period_us"] == 10_000 and not identity["commissioned"]
        assert identity["fw"] == "1.1.0" and identity["sdk"] == "mock"
        assert identity["boot_id"] == 0x0102030405060708
        if reason == "unknown_device":
            for frame in self.kind("identity"):
                assert frame["device_id"] is None
                assert "unknown_device" in frame["quality"]
        else:
            assert identity["device_id"] == "0102030405060708090a0b0c0d0e0f10"
        assert len(self.samples) >= 2 and self.health and self.encoder
        gaps = int(reason == "frame_gap")
        assert self.metrics["frame_gaps"] == gaps
        assert sum(r["frame_gap"] for r in self.records) == gaps
        # All Mock output is framed. Require exact, nonoverlapping offsets.
        lines = raw.splitlines(keepends=True)
        pos = 0
        for row, line in zip(self.records, lines, strict=True):
            assert line.startswith(b"@FB1 ") and line.endswith(b"\n")
            assert (row["offset"], row["length"]) == (pos, len(line))
            assert row["boot_id"] == identity["boot_id"] != 0
            assert row["kind"] in ("identity", "sample", "health", "event")
            assert {"session", "idle_token", "arm_epoch"}.isdisjoint(row)
            pos += len(line)
        for sample in self.samples:
            assert not sample["commissioned"] and not sample["permitted"]
            assert not sample["write_mask"] and not sample["fault_write_mask"]
            assert sample["applied_ticks"] == [0] * 4
            assert not sample["physical_off_confirmed"]
        exported = [r for r in self.csv["faults"] if r["type"] == "event"]
        keys = ("event_seq", "source", "phase", "mask", "status", "error",
                "related_seq", "related_us", "at_us", "offset", "cycle",
                "source_seq", "source_us")
        for event, row in zip(self.events, exported, strict=True):
            assert all(event[k] == int(row[k]) for k in keys), (event, row)


def raw_counts(n, missing=False):
    return [1000 + n, 0 if missing else 100, 2000 + n, 3000 + n]


def first_fault(trace, n, reason):
    """First cause and raw observations survive subsequent transactions."""
    missing = reason == BAD_SAMPLE
    after = [h for h in trace.health if h["cycle"] >= n]
    assert after
    for h in after:
        assert h["first_fault"] and h["faults"] == 1
        assert (h["first_cycle"], h["first_reason"]) == (n, reason)
        assert h["first_counts"] == raw_counts(n, missing)
        assert h["first_valid"] == (13 if missing else 15)
        assert h["first_wakes"] == (2 if reason == TIMING else 1)
        release = 500_000 + (n - 1) * 10_000
        assert h["first_release"] == release
        assert h["first_prior"] == release - 10_000 + 20
        assert h["first_start"] >= release
        assert h["first_end"] == h["first_start"] + 20
        assert h["first_done"] == h["first_start"] + 30
    first, = [e for e in trace.events
              if e["source"] == CONTROL and e["cycle"] == n]
    assert first["status"] == reason and first["phase"] == FAULT
    assert first["source_seq"] == (2 if reason == TIMING else 1)
    assert first["source_us"] == after[0]["first_release"]
    assert first["at_us"] == after[0]["first_done"]
    assert trace.samples[-1]["cycle"] > n
    for s in trace.samples:
        if s["cycle"] > n:
            assert (s["state"], s["reason"]) == (FAULT, reason)
            assert not s["odom_valid"] and s["valid"] == 0


def zero(trace):
    """One stationary socket, three equal raw rates, two nominal signs."""
    for s in trace.samples:
        n = s["cycle"]
        assert s["state"] == IDLE and s["disabled"] and s["fresh"]
        assert s["raw_valid"] == 15 and s["raw_counts"] == raw_counts(n)
        if n == 1:
            assert not s["odom_valid"] and not s["valid"]
        else:
            assert s["odom_valid"] and s["valid"] == 15
            assert s["measured"][1] == 0
    for before, after in zip(trace.encoder, trace.encoder[1:]):
        assert int(after["source_us"]) > int(before["source_us"])
        assert before["m2_count"] == after["m2_count"] == "100"
        assert int(after["m2_delta"]) == float(after["m2_mps"]) == 0
        dn = int(after["source_seq"]) - int(before["source_seq"])
        for i, sign in ((1, 1), (3, 1), (4, -1)):
            assert int(after[f"m{i}_delta"]) == dn
            # 1 count per 10 ms, nominal 76.159 um/count. Apply sign once.
            assert math.isclose(float(after[f"m{i}_mps"]),
                                sign * .0076159, rel_tol=1e-6)
    delta = trace.metrics["encoder"]["m2_delta"]
    assert delta["valid"] == len(trace.encoder) - 1 > 0
    assert delta["min"] == delta["max"] == 0
    for h in trace.health:
        assert h["missed"] == h["events_dropped"] == h["faults"] == 0
        assert h["p50_us"] == h["p95_us"] == h["p99_us"] == 100
        assert h["worst_us"] == 30
        assert (h["stack"], h["service_stack"], h["diag_stack"]) == (
            777, 555, 333)
        assert (h["heap_min"], h["largest"]) == (12345, 8765)
    imu = trace.csv["imu"][-1]
    for axis, a, g in zip("xyz", (1, -2, 300), (-4, 5, -6)):
        assert int(imu["accel_raw_" + axis]) == a
        assert int(imu["gyro_raw_" + axis]) == g
        assert math.isclose(float(imu["accel_mps2_" + axis]),
                            a * 9.80665 / 16384, rel_tol=1e-6)
        assert math.isclose(float(imu["gyro_radps_" + axis]),
                            math.radians(g / 131), rel_tol=1e-6)
    cell, echo = trace.csv["battery"][-1], trace.csv["sonar"][-1]
    assert (int(cell["adc_raw"]), int(cell["pin_mv"])) == (2123, 2020)
    assert math.isclose(float(cell["unfiltered_v"]), 2.02 * 5.02, rel_tol=1e-6)
    assert math.isclose(float(cell["voltage_v"]), 10.14, rel_tol=1e-6)
    assert int(echo["echo_us"]) == 2000
    assert math.isclose(float(echo["range_m"]), .343, rel_tol=1e-6)


def missing(trace, n):
    first_fault(trace, n, BAD_SAMPLE)
    events = [e for e in trace.events if e["source"] == CONTROL]
    failure, resumed = [e for e in events if n <= e["cycle"] <= n + 1]
    for e, cycle, mask in ((failure, n, 13), (resumed, n + 1, 15)):
        assert (e["cycle"], e["mask"]) == (cycle, mask)
        assert (e["phase"], e["status"]) == (FAULT, BAD_SAMPLE)
        assert e["raw_counts"] == raw_counts(cycle, mask == 13)
    # Even a delayed event between two good raw endpoints breaks M2's
    # trace. A valid M1 raw count is independent of the group estimate.
    row = next(r for r in trace.encoder if int(r["source_seq"]) >= n)
    assert row["m2_delta"] == "" and row["quality"]
    assert int(row["m1_count"]) == 1000 + int(row["source_seq"])
    assert all(row[f"m{i}_mps"] == "" for i in range(1, 5))
    sampled = int(row["source_seq"]) == n
    assert row["m2_count"] == ("" if sampled else "100")
    assert trace.samples[-1]["failed_wheel"] == 2
    return sampled


def stale(trace):
    s, = [s for s in trace.samples if s["tx_us"] - s["sample_us"] == 150_000]
    assert not s["fresh"] and not s["odom_valid"] and not s["valid"]
    assert s["raw_valid"] == 15 and s["raw_counts"][1] == 100
    assert s["imu_status"] == 5
    assert s["sonar_status"] == s["battery_status"] == 0
    # The injected stall stops every producer. Each stream expires on its
    # own boundary, once, without promoting repeated snapshots to new rows.
    for field, threshold in (("imu", 50_000), ("sonar", 250_000),
                             ("battery", 500_000)):
        for row in trace.samples:
            age = row["tx_us"] - row[field + "_us"]
            assert row[field + "_status"] == (5 if age >= threshold else 0)
        expired, = [r for r in trace.csv[field] if "stale" in r["quality"]]
        assert int(expired["age_us"]) >= threshold
    expired = [r for r in trace.encoder if "stale" in r["quality"]]
    assert expired
    for r in expired:
        assert not r["m2_count"] and not r["m2_delta"] and not r["m2_mps"]
    unique = len({s["cycle"] for s in trace.samples})
    assert len(trace.encoder) == unique + 1
    assert sum(r["m2_delta"] != "" for r in trace.encoder) == unique - 1


def frame_loss(work, trace, raw):
    # Remove the exact bytes of a middle sample sent by the same device.
    removed = trace.samples[len(trace.samples) // 2]
    begin = removed["offset"]
    loss = Trace(work, raw[:begin] + raw[begin + removed["length"]:],
                 "frame_gap")
    marked, = [r for r in loss.records if r["frame_gap"]]
    assert marked["frame_seq"] == removed["frame_seq"] + 1
    assert "frame_gap" in marked["quality"]
    assert len(loss.samples) == len(trace.samples) - 1
    assert [h["missed"] for h in trace.health] == [
        h["missed"] for h in loss.health]
    assert loss.metrics["device"]["missed"] == 0
    assert loss.metrics["device"]["samples_dropped"] == 0
    row = next(r for r in loss.encoder if int(r["frame_seq"]) >
               removed["frame_seq"])
    assert not row["m2_delta"] and row["quality"]
    assert int(loss.encoder[-1]["m2_delta"]) == 0


def backlog(trace):
    first_fault(trace, 21, TIMING)
    events = [e for e in trace.events if e["source"] == CONTROL]
    assert [(e["cycle"], e["status"], e["error"]) for e in events] == [
        (21, TIMING, 1), (22, TIMING, 0)]
    assert trace.health[-1]["timing_faults"] == 1
    assert trace.metrics["device"]["missed"] == 1
    assert trace.metrics["frame_gaps"] == 0
    assert trace.metrics["device"]["samples_dropped"] == 0


def interrupted_uart(trace):
    # A missed diagnostic slot produces no frame number. A short write
    # consumes one. Both are independent of control and event FIFO counts.
    assert len(trace.samples) == 59
    for h in trace.health:
        assert h["samples_dropped"] == 1
        assert h["missed"] == h["events_dropped"] == h["timing_faults"] == 0
    lost = trace.metrics["frame_gaps"]
    gaps = [b["tx_us"] - a["tx_us"] for a, b in
            zip(trace.samples, trace.samples[1:])]
    assert max(gaps) == (100_000 if lost else 135_000)
    assert trace.metrics["encoder"]["gaps"] == 1
    row, = [r for r in trace.encoder if r["gap"] == "1"]
    assert not row["m2_delta"] and "source_gap" in row["quality"]


def retries(trace):
    missing(trace, 21)
    changes = [e for e in trace.events if e["source"] == CONTROL]
    # Clearing a transient shutdown error cannot overwrite the first cause.
    assert [(e["cycle"], e["status"], e["error"]) for e in changes] == [
        (21, BAD_SAMPLE, 2), (22, BAD_SAMPLE, 2), (23, BAD_SAMPLE, 0)]
    off = [e for e in trace.events if e["source"] in (OFF_ERROR, RECOVERY)]
    a, b, recovery = off
    for event, cycle, mask in ((a, 21, 2), (b, 22, 8)):
        assert event["source"] == OFF_ERROR and event["phase"] == 7
        assert (event["cycle"], event["mask"]) == (cycle, mask)
        assert event["error"] == -1000 - cycle
    assert a["event_seq"] < b["event_seq"] < recovery["event_seq"]
    assert recovery["source"] == RECOVERY and recovery["cycle"] == 23
    assert recovery["phase"] == 7 and not recovery["error"]
    assert not recovery["mask"] and recovery["related_seq"] == b["event_seq"]
    assert recovery["related_us"] == b["at_us"]
    h, s = trace.health[-1], trace.samples[-1]
    assert h["off_failures"] == h["driver_off_failures"] == 2
    assert s["off_failed_mask"] == 10 and not s["off_failed"]
    assert s["off_requested"] and s["disabled"]
    # Cut precisely at recovery. The entire FIFO, including the first
    # fault report, was transmitted later than the end of either window.
    boundary = 720_030
    assert recovery["at_us"] == boundary
    for start, end in ((700_030, boundary), (boundary, 750_031)):
        out = trace.work / f"window-{start}"
        host("analyze", trace.work / "capture", "--out", out,
             "--from-us", str(start), "--to-us", str(end))
        assert not rows(out / "health.csv")
        faults = rows(out / "faults.csv")
        first = [r for r in faults if r["type"] == "first"]
        events = [r for r in faults if r["type"] == "event"]
        assert all(start <= int(r["at_us"]) < end for r in events)
        assert all(int(r["tx_us"]) >= end for r in events)
        shutdown = [r for r in events if int(r["source"]) != CONTROL]
        if end == boundary:
            assert [int(r["mask"]) for r in shutdown] == [2, 8]
            assert len(first) == 1
            assert int(first[0]["first_reason"]) == BAD_SAMPLE
        else:
            assert not first
            restored, = shutdown
            assert int(restored["source"]) == RECOVERY
            assert int(restored["related_seq"]) == b["event_seq"]


def overflow(trace):
    first_fault(trace, 21, OFF_FAILED)
    h, s = trace.health[-1], trace.samples[-1]
    assert h["queue_peak"] == 32 and h["events_dropped"] > 0
    assert h["off_failures"] == h["driver_off_failures"] == h["cycle"] - 20
    assert s["off_failed_mask"] == 2 and s["off_failed"] and not s["disabled"]
    assert trace.metrics["device"]["events_dropped"] == h["events_dropped"]
    # The FIFO still contains many older events. Its reported drops give
    # neither an exact missing range nor evidence of a subsequent recovery.
    assert not trace.metrics["event_gaps"]
    assert [e["event_seq"] for e in trace.events] == list(range(1, 12))
    off = [e for e in trace.events if e["source"] == OFF_ERROR]
    assert 0 < len(off) < h["off_failures"]
    assert not any(e["source"] == RECOVERY for e in trace.events)
    for e in off:
        assert e["mask"] == 2 and e["error"] == -1000 - e["cycle"]
    for a, b in zip(off, off[1:]):
        assert a["cycle"] < b["cycle"] and a["event_seq"] < b["event_seq"]


def wrap(trace):
    for s in trace.samples:
        assert s["raw_counts"][0] == (s["cycle"] - 22) % (1 << 32)
    after, = [r for r in trace.encoder if "m1:wrap" in r["quality"]]
    before = trace.encoder[trace.encoder.index(after) - 1]
    assert int(after["m1_count"]) < int(before["m1_count"])
    dn = int(after["source_seq"]) - int(before["source_seq"])
    assert int(after["m1_delta"]) == dn > 0


def sensor(trace):
    err, resumed = [e for e in trace.events if e["source"] == IMU]
    assert err["status"] == 2 and not err["mask"] & 1
    assert (err["source_seq"], err["source_us"]) == (20, 690_000)
    assert resumed["status"] == 0 and resumed["mask"] & 1
    assert (resumed["source_seq"], resumed["source_us"]) == (21, 710_000)
    assert resumed["accel_raw"] == [1, -2, 300]
    assert resumed["gyro_raw"] == [-4, 5, -6]
    assert err["event_seq"] < resumed["event_seq"]
    for source, n in ((SONAR, 31), (BATTERY, 41)):
        error, ok = [e for e in trace.events if e["source"] == source]
        for event, cycle, status in ((error, n, 4), (ok, n + 1, 0)):
            assert event["source_seq"] == cycle and event["status"] == status
            assert event["source_us"] == 500_000 + 10_000 * (cycle - 1)
            assert event["at_us"] == event["source_us"] + 30
            assert event["mask"] == 31
        if source == SONAR:
            assert (error["echo_us"], error["echo_reason"]) == (29_000, 6)
            assert (ok["echo_us"], ok["echo_reason"]) == (2_000, 1)
        else:
            assert (error["adc_raw"], error["adc_mv"]) == (4095, 3100)
            assert (ok["adc_raw"], ok["adc_mv"]) == (2123, 2020)
    # An out-of-range value is traceable but excluded from valid samples.
    echo, = [r for r in trace.csv["sonar"] if r["source_seq"] == "31"]
    assert not echo["echo_us"] and echo["observed_echo_us"] == "29000"
    cell, = [r for r in trace.csv["battery"] if r["source_seq"] == "41"]
    assert not cell["adc_raw"] and cell["observed_adc_raw"] == "4095"


def main(executable):
    sampled = 0
    unknown = ("missing-id", "hash-init", "hash-failed")
    reasons = {name: "unknown_device" for name in unknown}
    reasons["short-write"] = "frame_gap"
    checks = {"stale": stale, "backlog": backlog, "retries": retries,
              "overflow": overflow, "wrap": wrap, "sensor": sensor,
              "slow-uart": interrupted_uart, "short-write": interrupted_uart}
    cases = ("zero", *(f"missing{i}" for i in range(5)), *checks, *unknown)
    for name in cases:
        print("Testing", name, flush=True)
        raw = subprocess.run([executable, name, "--frames"], timeout=10,
                             check=True, stdout=subprocess.PIPE).stdout
        with tempfile.TemporaryDirectory() as folder:
            work = Path(folder)
            trace = Trace(work, raw, reasons.get(name))
            if name == "zero":
                zero(trace)
                frame_loss(work / "loss", trace, raw)
            elif name in unknown:
                zero(trace)
            elif name.startswith("missing"):
                sampled += missing(trace, 21 + int(name[-1]))
            else:
                checks[name](trace)
    assert sampled == 1, "expected one sampled fault and four between samples"
    print(f"PASS {len(cases)} production streams and one lost-frame replay")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
