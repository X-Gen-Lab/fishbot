"""Recheck a stable one-minute V1.1 capture offline. Never opens a port."""
import argparse
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory
from uuid import UUID

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.telemetry import MODE_IDS, VERSION
from tools.telemetry.analysis import AGE_US, analyze
from tools.telemetry.archive import digest, verify
from tools.telemetry.export import frame_index, normalize
from tools.telemetry.replay import decode, restore, Window

PERIOD = 10000
HEALTH_ERRORS = ("missed overrun off_failures driver_off_failures "
                 "timing_faults faults events_dropped samples_dropped "
                 "cause cleanup watchdog first_fault").split()
RESOURCES = "stack service_stack diag_stack heap_min largest".split()
SENSORS = {
    "imu": ("imu_kind", "accel_raw", "gyro_raw"),
    "sonar": ("echo_us", "echo_reason"),
    "battery": ("adc_raw", "adc_mv", "voltage_v"),
}


class IdentityError(ValueError):
    """Wrong source, target, firmware, or association between archives."""


def require(ok, problem):
    if not ok:
        raise IdentityError(problem)


def unique(items):
    if len(items) != len(dict(items)):
        raise ValueError("duplicate JSON field")
    return dict(items)


def build_identity(path, device, readback):
    """Directory input additionally checks bytes from the qualified package."""
    directory = path.is_dir()
    manifest = path / "build-manifest.json" if directory else path
    require(manifest.name == "build-manifest.json", "expected build manifest")
    data = json.loads(manifest.read_bytes(), object_pairs_hook=unique)
    require(data["project"] == "fishbot_chassis" and data["target"] == "esp32s3"
            and data["version"] == VERSION
            and isinstance(data["mode"], str) and data["mode"] in MODE_IDS
            and data["commissioned"] is False
            and data["physical_shutdown"] == "NOT_VERIFIED"
            and data["sdk"]["version"] == "v6.1.1", "unexpected build profile")
    app = "fishbot_chassis.bin"
    image = data["artifacts"][app]
    for text, size in ((device, 32), (readback, 64), (data["commit"], 40),
                       (data["config_sha256"], 64)):
        require(isinstance(text, str) and len(text) == size
                and re.fullmatch("[0-9a-f]+", text) and int(text, 16),
                "unknown identity or invalid digest")
    require(image["sha256"] == readback and type(image["bytes"]) is int
            and image["bytes"] > 0, "readback mismatch")
    if directory:
        sums = (path / "SHA256SUMS").read_text("ascii").splitlines()
        content = dict(sha256=readback, size=image["bytes"])
        require(digest(path / app) == content,
                "application bytes disagree with package")
        for name in ("build-manifest.json", app):
            expected = digest(path / name)["sha256"] + "  " + name
            require([s for s in sums if s.endswith("  " + name)] == [expected],
                    f"invalid SHA256SUMS for {name}")
    return dict(device_id=device, git=data["commit"],
                config=data["config_sha256"], fw=VERSION, sdk="v6.1.1",
                board="4WD V2", period_us=PERIOD,
                mode=MODE_IDS[data["mode"]], commissioned=0)


def archives(source, replay, expected):
    """Only an original single-connection capture and its unfiltered replay."""
    original, repeat = verify(source), verify(replay)
    require(original["operation"] == "capture"
            and "parent_manifest" not in original
            and repeat["operation"] == "replay"
            and repeat["parent_manifest"] == digest(source / "manifest.json"),
            "unrelated replay")
    whole = dict(segment=None, from_us=None, to_us=None)
    for data in (original, repeat):
        require(data["source"] == "serial" and data["origin"] == "unknown"
                and data["tool_version"] == VERSION and data["window"] == whole
                and data["device_id"] in (None, expected["device_id"])
                and len(data["connections"]) == 1
                and data["connections"][0]["port"]
                and len(data["segments"]) == 1, "wrong source, view or segment")
        port, claim = data["connections"][0], data.get("serial", {})
        require(claim.get("port") in ("auto", port["port"])
                and claim.get("baudrate") == 115200
                and claim.get("framing") == "8N1"
                and all(not claim.get(k) or claim[k] == port[k] for k in
                        ("usb", "location", "serial_number")),
                "serial settings mismatch")
        identity = data["segments"][0]["identity"]
        require(identity and identity["kind"] == "identity"
                and all(identity[k] == v for k, v in expected.items()),
                "FB1 identity mismatch")
        if not data["complete"] or data["source_errors"]:
            raise ValueError(f"incomplete recording: {data['reasons']}")
    require(UUID(original["capture_id"]).version == 4 and
            all(original[k] == repeat[k] for k in
                ("capture_id", "connections", "serial", "segments", "device_id",
                 "seconds", "started_at", "finished_at")),
            "inconsistent session metadata")
    if original["files"] != repeat["files"]:
        raise ValueError("capture and replay file digests differ")
    return original


def arrival_span(source, manifest):
    start = stop = None
    with (source / "arrival.jsonl").open("rb") as stream:
        port = json.loads(next(stream, b""), object_pairs_hook=unique)
        require(port["event"] == "open" and all(
            port[k] == value for k, value in manifest["connections"][0].items()
        ), "serial origin disagrees with arrival log")
        for line in stream:
            item = json.loads(line, object_pairs_hook=unique)
            if item["event"] != "data":
                raise ValueError("interrupted serial stream")
            stop = item["host_ns"]
            if start is None:
                start = stop
    return (stop - start) / 1e9 if start is not None else 0


def recompute(source, manifest, expected):
    """Derive the entire view again, even if both inputs have the same edits."""
    with TemporaryDirectory() as folder:
        out = Path(folder) / "replay"
        fresh = restore(source, out)
        normalize(out, decode(out, 997), fresh)
        if fresh["reasons"] or fresh["segments"] != manifest["segments"]:
            raise ValueError("raw input disagrees with decoded segment")
        records = Window(out, None, None, None)
        frame_index(out, records)
        metrics = analyze(records, out)
        require(metrics["nominal"]["config"] == expected["config"],
                "local configuration differs from device")
        for path in sorted(out.iterdir()):
            if digest(path) != manifest["files"].get(path.name):
                raise ValueError(f"recomputed file differs: {path.name}")
        yield from records


def conversions(row, previous, check):
    # Relative tolerance is for float32 calculation versus binary64 only.
    def same(a, b):
        return a is not None and math.isclose(a, b, rel_tol=5e-7)
    check(0 < row["adc_raw"] < 4095 and 0 < row["adc_mv"] <= 3300
          and same(row["unfiltered_v"], row["adc_mv"] * .00502),
          "voltage_conversion", row)
    # The firmware filter is a convex combination of valid pin readings.
    # Only adjacent attempts support recomputing the actual filter step.
    value = row["voltage_v"]
    check(value is not None and .00502 * (1 - 5e-7) <= value <=
          3300 * .00502 * (1 + 5e-7), "voltage_filter", row)
    if (previous and previous["voltage_v"] is not None
            and row["unfiltered_v"] is not None
            and (row["battery_seq"] - previous["battery_seq"]) % 2**32 == 1):
        old = previous["voltage_v"]
        check(same(value, old + .25 * (row["unfiltered_v"] - old)),
              "voltage_filter", row)
    check(row["echo_reason"] == 1 and row["range_m"] is not None
          and .02 <= row["range_m"] <= 4
          and same(row["range_m"], row["echo_us"] * .0001715),
          "echo_conversion", row)
    mpu = row["imu_kind"] == 1
    check(not row["imu_fused"], "imu_fused", row)
    if previous:
        check(previous["imu_kind"] == row["imu_kind"], "imu_kind", row)
    scales = dict(accel=9.80665 * (1 / 16384 if mpu else .000061),
                  gyro=.01745329252 * (1 / 131 if mpu else .00875))
    for source, scale in scales.items():
        check(row["imu_kind"] in (1, 2) and all(
            same(value, raw * scale)
            for raw, value in zip(row[source + "_raw"], row[source])
        ), source + "_conversion", row)


def sensors(row, previous, check):
    check(row["sensor_valid"] == 31, "sensor_mask", row)
    check(not row["led_failed"], "led_failed", row)
    for sensor, fields in SENSORS.items():
        stamp, seq = sensor + "_us", sensor + "_seq"
        age = row["tx_us"] - row[stamp]
        check(not row[sensor + "_status"], sensor + "_status", row)
        check(row[stamp] > 0 and 0 <= age < AGE_US[sensor],
              sensor + "_time", row)
        if previous:
            step = (row[seq] - previous[seq]) & 0xffffffff
            # Downsampled streams can skip sequence numbers. Repeated reads
            # of a slower sensor must retain the same stamp and values.
            if step:
                check(step < 2**31 and row[stamp] > previous[stamp],
                      sensor + "_sequence", row)
            else:
                check(row[stamp] == previous[stamp] and
                      all(row[k] == previous[k] for k in fields),
                      sensor + "_sequence", row)
    conversions(row, previous, check)


def observe(rows, manifest, span, result):
    """Keep the first byte offset for each failure, plus occurrence counts."""
    counts, issues = Counter(), {}
    samples, health = [], []
    slots = {}
    changed = [0] * 4
    last_cycle = 0

    def check(ok, name, row=None):
        if not ok:
            issue = issues.setdefault(name, dict(
                count=0, first_offset=row["offset"] if row else None))
            issue["count"] += 1

    for row in rows:
        kind = row["kind"]
        counts[kind] += 1
        if kind in ("sample", "health"):
            check(row["cycle"] >= last_cycle, "publication_order", row)
            last_cycle = row["cycle"]
        if kind in ("identity", "health"):
            if kind in slots:
                check(len(samples) - slots[kind] == 20, "sample_cadence", row)
            slots[kind] = len(samples)
        if kind == "sample":
            check(row["boot"] == 3 and row["state"] == 1 and row["reason"] == 0
                  and row["off_requested"] and row["disabled"]
                  and not any(row[k] for k in (
                      "failed_wheel", "off_failed", "permitted", "commissioned",
                      "physical_off_confirmed", "write_mask",
                      "fault_write_mask", "write_failed_mask",
                      "off_failed_mask"))
                  and not any(row["applied_ticks"]), "disabled", row)
            check(row["raw_valid"] == row["valid"] == 15 and row["odom_valid"]
                  and row["fresh"] and row["previous"] == row["end"],
                  "encoder", row)
            start, end, tx = row["start"], row["end"], row["tx_us"]
            release, done = row["release"], row["sample_us"]
            check(0 < release <= start <= end <= done <= tx
                  and end - start <= 1000 and done - release < PERIOD
                  and tx - done < AGE_US["encoder"] and row["wakes"] == 1
                  and row["commit_valid"] and row["commit_us"] <= done - end
                  and not row["timing_failed"], "timing", row)
            if samples:
                last = samples[-1]
                diff = row["cycle"] - last["cycle"]
                check(diff > 0 and release - last["release"] == diff * PERIOD,
                      "timing", row)
                for i, value in enumerate(row["raw_counts"]):
                    changed[i] += value != last["raw_counts"][i]
            sensors(row, samples[-1] if samples else None, check)
            samples.append(row)
        elif kind == "health":
            for k in HEALTH_ERRORS:
                check(not row[k], k, row)
            for k in RESOURCES:
                check(row[k] > 0, k, row)
            check(0 < row["observations"] == row["cycle"]
                  and 0 < row["worst_us"] < PERIOD and row["span_us"] <= 1000
                  and 0 < row["p50_us"] <= row["p95_us"] <= row["p99_us"]
                  <= PERIOD and (not health or (
                      row["cycle"] > health[-1]["cycle"]
                      and row["worst_us"] >= health[-1]["worst_us"])),
                  "health", row)
            health.append(row)
        elif kind == "event":
            check(row["source"] >= 4 and not row["status"],
                  "unexpected_event", row)
        elif kind == "legacy_report":
            check(row["boot"] == 3 and row["state"] == 1 and row["fresh"]
                  and row["off_requested"] and row["disabled"] and not any(
                      row[k] for k in ("reason wheel commissioned write "
                                       "first_write timing_faults missed "
                                       "overrun off_failed off_failures "
                                       "hw_api_failures off_mask "
                                       "write_fail_mask imu sonar battery "
                                       "led_failed").split()), "text", row)
        elif kind == "log":
            check(row.get("level") not in ("E", "W") and (
                not row["offset"] or "non_ascii" not in row["quality"]
            ), "device_log", row)

    tx = [r["tx_us"] for r in samples]
    elapsed = (tx[-1] - tx[0]) / 1e6 if tx else 0
    wall = (datetime.fromisoformat(manifest["finished_at"]) -
            datetime.fromisoformat(manifest["started_at"])).total_seconds()
    # A 60 s read can begin and end inside a one-second reporting period.
    check(manifest["seconds"] >= 60 and wall >= 60 and min(span, elapsed) >= 59
          and len(tx) >= 59 * 20 and min(counts["identity"], len(health)) >= 59,
          "duration")
    check(not any(changed) and not any(any(r["measured"]) for r in samples),
          "encoder_change")
    sources = {}
    for name in SENSORS:
        unique = {(s[name + "_seq"], s[name + "_us"]) for s in samples}
        sources[name] = len(unique)
    result.update(
        counts=counts, issues=issues, host_span_s=span, sample_span_s=elapsed,
        sample_hz=(len(tx) - 1) / elapsed if elapsed else None,
        max_tx_gap_us=max((b - a for a, b in zip(tx, tx[1:])), default=None),
        encoder_changes=changed, unique_sources=sources,
        min_bytes={k: min((r[k] for r in health), default=None)
                   for k in RESOURCES},
        latest_health=health[-1] if health else None)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("replay", type=Path)
    parser.add_argument("build", type=Path)
    parser.add_argument("--device-id", required=True, type=str.lower)
    parser.add_argument("--readback-sha256", required=True, type=str.lower)
    args = parser.parse_args(argv)
    result = dict(scope="static_serial", hardware_qualification="NOT_ISSUED",
                  physical_shutdown="NOT_VERIFIED")
    status = 2
    try:
        identity = build_identity(args.build, args.device_id,
                                  args.readback_sha256)
        status = 1
        data = archives(args.source, args.replay, identity)
        result.update(identity=identity, capture_id=data["capture_id"],
                      raw_sha256=data["files"]["raw.bin"]["sha256"],
                      readback_sha256=args.readback_sha256,
                      package_checked=args.build.is_dir(),
                      boot_id=data["segments"][0]["identity"]["boot_id"])
        span = arrival_span(args.source, data)
        observe(recompute(args.source, data, identity), data, span, result)
        status = int(bool(result["issues"]))
    except IdentityError as exc:
        status = 2
        result["error"] = str(exc)
    except (ValueError, OSError, KeyError, TypeError, IndexError,
            AttributeError, OverflowError) as exc:
        result["error"] = str(exc)
    result["verdict"] = ("PASS", "DATA_ERROR", "IDENTITY_ERROR")[status]
    print(json.dumps(result, sort_keys=True, allow_nan=False))
    return status


if __name__ == "__main__":
    sys.exit(main())
