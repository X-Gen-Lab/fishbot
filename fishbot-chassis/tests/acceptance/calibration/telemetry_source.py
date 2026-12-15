"""Bridge verified WP03 archives to WP05, without a serial adapter."""

import sys
from datetime import datetime, timedelta
from pathlib import Path

from evidence import decode, require, sha, utc

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from tools.telemetry import analysis, replay


def inspect_archive(folder):
    manifest = replay.verify(folder)
    metrics = decode((folder / "metrics.json").read_bytes())
    by_segment = {s["segment"]: s for s in metrics["segments"]}
    result = []
    for segment in manifest["segments"]:
        index = segment["segment"]
        data = by_segment.get(index, {})
        identity = segment.get("identity") or {}
        sources = {
            "encoder": ("encoder", [f"m{i}_count" for i in range(1, 5)]),
            "imu": ("imu", [f"{name}_{axis}"
                            for name in ("accel_mps2", "gyro_radps")
                            for axis in "xyz"]),
            "voltage": ("battery", ["pin_mv"]),
            "sonar": ("sonar", ["echo_us", "no_echo", "reasons"])
        }
        candidates = {}
        for kind, (source, fields) in sources.items():
            items = data.get(source, {})
            candidates[kind] = {
                "status": "evidence_insufficient",
                "observations": {key: items.get(key) for key in fields}
            }
        result.append({
            "segment": index, "candidates": candidates,
            "identity": {k: identity.get(k)
                         for k in ("device_id", "git", "config", "fw", "board")}
        })
    return {
        "status": "evidence_insufficient",
        "missing": ["frozen_plan", "independent_reference", "holdout"],
        "capture_id": manifest["capture_id"], "source": manifest["source"],
        "origin": manifest.get("origin"),
        "complete": manifest["complete"], "reasons": manifest["reasons"],
        "manifest_sha256": sha((folder / "manifest.json").read_bytes()),
        "raw_sha256": manifest["files"]["raw.bin"]["sha256"],
        "segments": result
    }


def status_of(kind, row):
    if kind == "sonar":
        if row["_status"] == "no_echo":
            return {2: "no_echo", 3: "no_echo", 4: "multiple",
                    5: "saturated"}.get(row["echo_reason"], "missing")
        if row["_status"] == "out_of_range" and row["echo_reason"] == 6:
            return "out_of_range"
        if row["echo_reason"] != 1:
            return "missing"
    if row["_status"] == "out_of_range" or "saturated" in row["quality"]:
        return "saturated"
    if row["_status"] != "ok":
        return "missing"
    if kind == "encoder":
        return "ok" if row["raw_valid"] else "missing"
    keys = {
        "imu": ("accel_mps2_x", "gyro_radps_x"),
        "voltage": ("pin_mv",), "sonar": ("echo_us",)
    }
    valid = all(row.get(k) is not None for k in keys[kind])
    return "ok" if valid else "missing"


def verify_window(kind, samples, rows, first, last):
    """Check all source measurements, including failed and unpaired rows."""
    actual = {}
    for row in rows:
        stamp = row["source_us"] or row["tx_us"]
        if first <= stamp <= last:
            require(stamp not in actual, "ambiguous source timestamp")
            require(stamp == first or not row["gap"],
                    "unresolved gap in source window")
            actual[stamp] = row
    if kind != "encoder":
        expected = [(r["t_us"], r["status"]) for r in samples]
        observed = [(t, status_of(kind, r)) for t, r in actual.items()]
        require(observed == expected,
                "source window mismatch: missing, changed or omitted sample")
    else:
        # Displacement labels cover intervals, not every intermediate frame.
        for r in samples:
            end = r["t_us"]
            require(end in actual, "encoder endpoint absent")
            if r["status"] != "ok":
                require(status_of(kind, actual[end]) == r["status"],
                        "invalid encoder status")
                continue
            start = r["start_us"]
            require(start in actual, "encoder start absent")
            motor = r["socket"].lower()
            for t, point in actual.items():
                if start < t <= end:
                    require(not point["gap"]
                            and point.get(motor + "_delta") is not None,
                            "unresolved encoder interval")
    return actual


def verify_device(folder, part, capture, seen, frozen):
    link = capture.get("telemetry")
    require(link, "device evidence must bind a WP03 archive")
    archive = folder / "telemetry" / part
    require((archive / "manifest.json").is_file(), "missing device archive")
    manifest = replay.verify(archive)
    require(sha((archive / "manifest.json").read_bytes())
            == link["manifest_sha256"], "archive manifest mismatch")
    require(manifest["complete"] and manifest["source"] == "serial"
            and manifest.get("origin") in ("unknown", "recording", "device")
            and not manifest.get("parent_manifest"),
            "complete serial archive required")
    start = datetime.fromisoformat(manifest["started_at"])
    stop = datetime.fromisoformat(manifest["finished_at"])
    samples = capture["samples"]
    first = min(r.get("start_us", r["t_us"]) for r in samples)
    last = samples[-1]["t_us"]
    when = utc(capture["captured_at"])
    duration = timedelta(microseconds=last - first)
    require(frozen < start and start.replace(microsecond=0) <= when
            and when + duration <= stop and duration <= stop - start,
            "capture date disagrees with serial archive")
    raw_hash = manifest["files"]["raw.bin"]["sha256"]
    for token in (manifest["capture_id"], raw_hash):
        require(("archive", token) not in seen, "duplicate telemetry archive")
        seen.add(("archive", token))
    scope = capture["scope"]
    kind = scope["kind"]
    segment = link["segment"]
    boots = set()

    def frames():
        identity = False
        for frame in replay.decode(archive, 4096):
            if frame["segment"] != segment:
                continue
            if "boot_id" in frame:
                boots.add(frame["boot_id"])
            if frame["kind"] == "identity":
                require(frame["device_id"] == scope["device"]
                        and frame["git"] == scope["git"]
                        and frame["config"] == scope["config_sha256"],
                        "device, firmware or configuration changed")
                identity = True
            yield frame
        require(identity, "no firmware identity in segment")

    source = "battery" if kind == "voltage" else kind
    rows = analysis.source_rows(frames(), segment, source)
    require(len(boots) == 1, "missing or mixed boot identity")
    boot = boots.pop()
    for entry in seen:
        if isinstance(entry, tuple) and entry[:2] == ("boot", boot):
            require(first > entry[2], "overlap or time reversal in same boot")
    seen.add(("boot", boot, last))
    actual = verify_window(kind, samples, rows, first, last)
    for r in samples:
        if r["status"] != "ok":
            continue
        row = actual[r["t_us"]]
        if kind == "encoder":
            key = r["socket"].lower() + "_count"
            for time, count in (("start_us", "start_count"),
                                ("t_us", "end_count")):
                require(actual[r[time]].get(key) == r[count],
                        "invalid or mismatched encoder endpoint")
        elif kind == "imu":
            for axis in ("accel_mps2", "gyro_radps"):
                require([row.get(axis + "_" + i) for i in "xyz"] == r[axis],
                        "IMU mismatch")
            require("saturated" not in row["quality"], "IMU saturated")
        elif kind == "voltage":
            require(row.get("pin_mv") == r["pin_mv"], "ADC pin mismatch")
        else:
            require(row.get("echo_us") == r["echo_us"], "echo mismatch")
