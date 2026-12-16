"""Offline FB1 static IMU candidates. Does not modify device calibration."""

import argparse
import json
import math
from pathlib import Path
import re
import statistics
import sys

from evidence import decode, sha
from models import AXES, POSES, EvidenceGap, axes, inertial, require

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "fishbot-chassis"))
from tools.telemetry import analysis, replay


GRAVITY = 9.80665
IDENTITY = ("device_id", "git", "config", "fw", "sdk", "board",
            "period_us", "mode", "commissioned")
COUNTERS = ("faults", "first_fault", "off_failures", "driver_off_failures",
            "missed", "overrun", "timing_faults", "samples_dropped",
            "events_dropped", "watchdog", "cause", "cleanup")


def read(path):
    """Compare a full archive to its raw replay when available."""
    path = Path(path)
    if path.is_dir():
        path = path / "records.jsonl"
    raw = path.read_bytes()
    require(raw.endswith(b"\n"), "empty or truncated JSONL")
    rows = [decode(line) for line in raw.splitlines()]
    require(all(isinstance(r, dict) and "kind" in r for r in rows),
            "expected decoded JSONL frames, not a calibration candidate")
    source = dict(records_sha256=sha(raw), format="decoded_jsonl")
    folder = path.parent
    if (folder / "manifest.json").exists():
        manifest = replay.verify(folder)
        require(manifest["complete"] and
                manifest["files"]["records.jsonl"]["sha256"] == sha(raw),
                "incomplete or inconsistent archive")
        frames = replay.decode(folder, 4096)
        for row in rows:
            original = next(frames, None)
            require(original is not None, "missing frame in raw replay")
            if row["kind"] == "sample":
                # Early FB1 decoders did not expose the two newer flag bits.
                row.setdefault("after_grant", False)
                row.setdefault("arm_deferred", False)
            require(row == original, "records disagree with raw replay")
        require(next(frames, None) is None, "incomplete decoded stream")
        source.update(format="telemetry", origin=manifest["source"],
                      raw_sha256=manifest["files"]["raw.bin"]["sha256"])
    return source, rows


def identity(row):
    ident = {k: row[k] for k in IDENTITY}
    for key, width in (("device_id", 32), ("git", 40), ("config", 64)):
        value = ident[key]
        require(value and re.fullmatch(r"[0-9a-f]+", value)
                and len(value) == width and value.strip("0"),
                f"missing {key}")
    require(ident["board"] == "4WD V2" and ident["period_us"] == 10000,
            "unsupported board or period")
    return ident


def sample(row, previous):
    require(row["boot"] == 3 and row["state"] == 1 and row["reason"] in (0, 1)
            and row["raw_valid"] == row["valid"] == 15
            and all(row[k] is True for k in ("fresh", "commit_valid",
                    "odom_valid", "disabled", "off_requested"))
            and not any(row[k] for k in ("permitted", "off_failed",
                "timing_failed", "write_mask", "off_failed_mask",
                "write_failed_mask", "fault_write_mask", "failed_wheel"))
            and row["applied_ticks"] == [0] * 4
            and row["measured"] == [0] * 4
            and row.get("station_target", [0] * 3) == [0] * 3,
            "moving, invalid feedback or fault")
    counts = row["raw_counts"]
    require(len(counts) == 4 and all(type(n) is int and 0 <= n < 2**32
                                     for n in counts), "invalid counts")
    kind = row["imu_kind"]
    require(kind in (1, 2) and row["sensor_valid"] & 1
            and row["imu_status"] == 0, "missing IMU")
    tx, at = row["tx_us"], row["imu_us"]
    require(all(type(row[k]) is int and row[k] > 0
                for k in ("end", "sample_us", "cycle", "imu_us"))
            and type(row["imu_seq"]) is int and 0 <= row["imu_seq"] < 2**32
            and row["end"] <= row["sample_us"] <= tx
            and tx - row["sample_us"] < analysis.AGE_US["encoder"]
            and at > 0 and 0 <= tx - at < analysis.AGE_US["imu"],
            "stale measurement")
    if previous:
        step = (row["imu_seq"] - previous["imu_seq"]) % 2**32
        require(kind == previous["imu_kind"]
                and counts == previous["raw_counts"]
                and row["cycle"] > previous["cycle"] and 0 < step < 2**31
                and 0 < at - previous["imu_us"] <= 75000
                and 0 < row["end"] - previous["end"] <= 75000,
                "movement, repeated data or timestamp gap")
    scales = {"accel": GRAVITY * (1 / 16384 if kind == 1 else .000061),
              "gyro": .01745329252 * (1 / 131 if kind == 1 else .00875)}
    for field, scale in scales.items():
        codes, values = row[field + "_raw"], row[field]
        require(len(codes) == len(values) == 3 and all(
            type(c) is int and -32768 < c < 32767
            and type(v) in (float, int)
            and math.isclose(v, c * scale, rel_tol=5e-7)
            for c, v in zip(codes, values)), f"invalid {field} conversion")
    return dict(t_us=at, accel_mps2=row["accel"], gyro_radps=row["gyro"])


def window(path):
    source, rows = read(path)
    # Link.record seeds the last identity, health and sample in offset order.
    # Only those cached headers may predate the contiguous sample stream.
    seeded = ({r["kind"] for r in rows[:3]} == {"identity", "health", "sample"}
              and any("station_target" in r for r in rows[:3]))
    ident = previous = last = None
    points = []
    healthy = False
    for i, row in enumerate(rows):
        kind = row["kind"]
        require(row["segment"] == rows[0]["segment"], "multiple segments")
        if kind in ("log", "legacy_report", "legacy_identity"):
            require(set(row["quality"]) <= {
                "partial_head", "legacy_head", "legacy_tail"}, "bad text log")
            continue
        require(kind in ("identity", "sample", "health", "event")
                and row["version"] == 1
                and type(row["boot_id"]) is int and 0 < row["boot_id"] < 2**64
                and type(row["frame_seq"]) is int
                and 0 <= row["frame_seq"] < 2**32
                and type(row["tx_us"]) is int and row["tx_us"] > 0
                and not row["frame_gap"] and not row["quality"],
                f"invalid or missing FB1 frame at line {i + 1}")
        if last:
            step = (row["frame_seq"] - last["frame_seq"]) % 2**32
            require(row["boot_id"] == last["boot_id"]
                    and row["tx_us"] >= last["tx_us"]
                    and (step == 1 or seeded and i < 3 and 0 < step < 2**31),
                    f"boot change or sequence gap at line {i + 1}")
        last = row
        if kind == "identity":
            current = identity(row)
            require(ident is None or current == ident, "identity change")
            ident = current
        elif kind == "sample":
            points.append(sample(row, previous))
            previous = row
        elif kind == "health":
            require(not any(row[k] for k in COUNTERS), "unhealthy recording")
            healthy = True
        else:
            require(row["source"] in (5, 6, 7),
                    "IMU, control or shutdown event during static capture")
    require(ident and healthy and len(points) >= 100
            and points[-1]["t_us"] - points[0]["t_us"] >= 5000000,
            "need identity, health and at least five seconds of samples")
    ident["imu_kind"] = previous["imu_kind"]
    source.update(boot_id=str(last["boot_id"]), segment=last["segment"],
                  start_us=points[0]["t_us"], end_us=points[-1]["t_us"],
                  n=len(points))
    return ident, source, points


def describe(points):
    accel = axes(points, "accel_mps2")
    gyro = axes(points, "gyro_radps")
    # Reject the entire window on motion. Never trim high residuals.
    require(abs(math.hypot(*accel) - GRAVITY) <= 1 and math.hypot(*gyro) <= .12
            and all(math.dist(p["accel_mps2"], accel) <= .45 and
                    math.dist(p["gyro_radps"], gyro) <= .025 for p in points),
            "gravity or angular velocity inconsistent with rest")
    i = max(range(3), key=lambda i: abs(accel[i]))
    tilt = math.degrees(math.acos(min(1., abs(accel[i]) / math.hypot(*accel))))
    up = ("+" if accel[i] > 0 else "-") + AXES[i] if tilt <= 12 else None
    return dict(chip_up=up, tilt_deg=tilt, chip_bias_radps=gyro,
                chip_std_radps=axes(points, "gyro_radps", statistics.stdev),
                chip_mean_mps2=accel,
                chip_std_mps2=axes(points, "accel_mps2", statistics.stdev),
                max_interval_us=max(b["t_us"] - a["t_us"]
                                    for a, b in zip(points, points[1:])))


def upright_bias(path, reference, windows):
    ident, meta, points = window(path)
    require(ident == reference, "upright recording identity mismatch")
    for old in windows:
        if old["boot_id"] == meta["boot_id"]:
            require(meta["end_us"] < old["start_us"]
                    or meta["start_us"] > old["end_us"],
                    "upright recording overlaps a pose window")
    bias = dict(meta, **describe(points))
    up = next(w for w in windows if w["pose"] == "+z")
    require(bias["chip_up"] == up["chip_up"] and
            math.dist(bias["chip_mean_mps2"], up["chip_mean_mps2"]) <= .5,
            "upright recording disagrees with +Z")
    return bias


def analyze(mode, paths, bias_from=None):
    require(mode in ("static", "six") and paths
            and (mode != "six" or len(paths) == 6), "invalid window count")
    require(bias_from is None or mode == "six", "--bias-from requires six")
    windows, holdout, labeled = [], [], []
    reference = None
    for index, path in enumerate(paths):
        ident, meta, points = window(path)
        if reference is None:
            reference = ident
        require(reference == ident, "mixed devices, firmware or configuration")
        for old in windows:
            if old["boot_id"] == meta["boot_id"]:
                require(meta["start_us"] > old["end_us"],
                        "reused, overlapping or reordered samples")
        w = dict(meta, **describe(points))
        if mode == "six":
            w["pose"] = POSES[index]
            require(w["chip_up"], "ambiguous pose")
            labeled.extend(dict(p, window=str(index), pose=w["pose"],
                                gravity_mps2=GRAVITY) for p in points)
        elif index:
            first = windows[0]
            require(math.dist(w["chip_mean_mps2"], first["chip_mean_mps2"])
                    <= .5, "static pose changed")
            bias = first["chip_bias_radps"]
            residual = [math.dist(p["gyro_radps"], bias) for p in points]
            holdout.append(dict(
                window=index, bias_delta_radps=[
                    b - a for a, b in zip(bias, w["chip_bias_radps"])],
                rms_radps=math.sqrt(statistics.fmean(x*x for x in residual)),
                max_radps=max(residual)))
        windows.append(w)
    if mode == "six":
        params, _, _, _ = inertial(labeled, None)
        mapping = params["body_xyz_from_chip"]
        for w in windows:
            axis = mapping[AXES.index(w["pose"][1])]
            sign = "+" if w["pose"][0] == axis[0] else "-"
            require(w["chip_up"] == sign + axis[1], "pose pair mismatch")
        candidate = dict(params, chip_up=mapping[2])
    else:
        candidate = dict(chip_bias_radps=windows[0]["chip_bias_radps"],
                         chip_up=windows[0]["chip_up"], body_xyz_from_chip=None)
    report = dict(status="candidate", commissioned=False, mode=mode,
                  identity=reference, windows=windows, candidate=candidate,
                  holdout=holdout)
    if bias_from is not None:
        bias = upright_bias(bias_from, reference, windows)
        report.update(six_face_candidate=candidate, bias_window=bias)
        report["candidate"] = dict(
            candidate, bias_source="upright",
            chip_bias_radps=bias["chip_bias_radps"],
            se_bias_radps=[s / math.sqrt(bias["n"])
                           for s in bias["chip_std_radps"]])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("static", "six"))
    parser.add_argument("paths", type=Path, nargs="+")
    parser.add_argument("--bias-from", type=Path,
                        help="independent upright recording for six poses")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    try:
        report = analyze(args.mode, args.paths, args.bias_from)
        body = json.dumps(report, allow_nan=False, indent=2) + "\n"
        if args.out is None:
            sys.stdout.write(body)
        else:
            dest = args.out.resolve()
            require(not dest.is_relative_to(REPO), "output inside repository")
            with dest.open("x", encoding="utf-8", newline="\n") as out:
                out.write(body)
    except (EvidenceGap, ValueError, TypeError, OSError, KeyError,
            ArithmeticError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
