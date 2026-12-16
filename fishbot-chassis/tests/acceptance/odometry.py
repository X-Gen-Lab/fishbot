"""Offline wheel-only displacement and independent T08 reference comparison."""
import argparse
import base64
from contextlib import redirect_stdout
import csv
from decimal import Decimal, localcontext
import hashlib
import io
import json
import math
from pathlib import Path
import re
import struct
import sys

from bench import check_t08

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.telemetry import protocol as fb


AXES = dict(forward="x_m", lateral="y_m", turn="yaw_deg")
SIGNS = dict(forward=(1, 1, 1, 1), lateral=(-1, 1, 1, -1),
             turn=(-1, 1, -1, 1))
RUNS = ["mode", "trial", "capture_id", "records", "reference"]
TRACE = ["capture_id", "source", "device_id", "boot_id", "mode", "end_us",
         "value"]
BENCH = ["mode", "trial", "external", "wheel"]
KINDS = {name: key for key, (name, _) in fb.PAYLOADS.items()}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def unique(items):
    result = dict(items)
    require(len(result) == len(items), "duplicate JSON field")
    return result


def reject_constant(value):
    raise ValueError(f"non-finite JSON number: {value}")


def geometry():
    config = {key: json.loads((ROOT / "config" / f"{key}.json").read_bytes())
              for key in ("board", "calibration", "chassis")}
    data = json.dumps(config, sort_keys=True, separators=(",", ":"))
    require(config["chassis"]["chassis"] == "mecanum_x", "need Mecanum X")
    cal = config["calibration"]
    return (hashlib.sha256(data.encode()).hexdigest(),
            [a * b for a, b in zip(cal["meters_per_count"],
                                   cal["encoder_sign"], strict=True)],
            (cal["wheelbase_m"] + cal["track_m"]) / 2,
            config["chassis"]["control"]["max_feedback_mps"])


def checked(row):
    """Repack decoded values to check FB1 CRC and reject edited flags."""
    key = KINDS[row["kind"]]
    buf = bytearray(fb.HEADER.pack(
        row["version"], key, row["payload_length"], row["boot_id"],
        row["frame_seq"], row["tx_us"]))
    for name, field in fb.PAYLOADS[key][1]:
        value = row[name]
        if key == 1 and isinstance(value, str):
            value = (bytes.fromhex(value) if name == "device_id"
                     else value.encode("ascii"))
        if value is None and name in ("range_m", "voltage_v", "unfiltered_v"):
            value = math.nan
        buf.extend(field.pack(*(value if isinstance(value, list) else [value])))
    buf.extend(fb.CRC.pack(row["crc32"]))
    clean = fb.decode_line(fb.PREFIX + base64.b64encode(buf))
    require(all(row[k] == v and type(row[k]) is type(v)
                for k, v in clean.items()), "changed FB1 fields")
    return clean


def load(path, expected):
    digest = hashlib.sha256()
    samples = []
    identity = last = segment = None
    with path.open("rb") as stream:
        for number, line in enumerate(stream, 1):
            digest.update(line)
            try:
                require(line.endswith(b"\n"), "truncated JSONL")
                row = json.loads(line, object_pairs_hook=unique,
                                 parse_constant=reject_constant)
                require(isinstance(row, dict), "invalid record")
                if "kind" not in row and row.get("op") in (1, 2, 3):
                    continue  # Local test harness command, never a measurement.
                require(row["quality"] == [], "bad quality")
                if row["kind"] in ("log", "legacy_report", "legacy_identity"):
                    continue
                require(row["kind"] in KINDS and row["frame_gap"] == 0,
                        "invalid record or frame gap")
                if segment is None:
                    segment = row["segment"]
                require(row["segment"] == segment, "changed segment")
                frame = checked(row)
                if last:
                    require(frame["boot_id"] == last["boot_id"] and
                            frame["tx_us"] >= last["tx_us"], "boot or clock")
                    # Link.record seeds identity/health before the first sample.
                    if samples:
                        require((frame["frame_seq"] - last["frame_seq"])
                                % 2**32 == 1, "FB1 discontinuity")
                last = frame
                if frame["kind"] == "identity":
                    stamp = {k: frame[k] for k, _ in fb.PAYLOADS[1][1]}
                    require(identity is None or stamp == identity,
                            "identity changed")
                    identity = stamp
                elif frame["kind"] == "sample":
                    require(frame["fresh"] and frame["odom_valid"]
                            and frame["commit_valid"] and frame["boot"] == 3
                            and frame["raw_valid"] == frame["valid"] == 15
                            and 1 <= frame["state"] <= 4
                            and frame["reason"] in (0, 1)
                            and 0 < frame["end"] <= frame["sample_us"]
                            <= frame["tx_us"] < frame["sample_us"] + 150000
                            and not any(frame[k] for k in (
                                "timing_failed", "off_failed", "failed_wheel",
                                "write_failed_mask", "off_failed_mask")),
                            "invalid feedback or motion fault")
                    samples.append(frame)
                elif frame["kind"] == "health":
                    require(not any(frame[k] for k in (
                        "missed", "faults", "timing_faults", "off_failures",
                        "driver_off_failures", "overrun", "samples_dropped")),
                        "health fault")
                elif frame["source"] == 1:
                    raise ValueError("shutdown failure")
            except (KeyError, TypeError, struct.error, OverflowError,
                    ValueError) as exc:
                raise ValueError(f"{path}:{number}: {exc}") from exc
    require(samples and identity and identity["device_id"]
            and identity["git"] not in ("unknown", "0" * 40)
            and identity["config"] == expected
            and identity["period_us"] == 10000
            and identity["board"] == "4WD V2",
            "missing data or incompatible identity/configuration")
    return samples, identity, digest.hexdigest()


def stationary(rows):
    origin = rows[0]
    for sample in rows:
        require(sample["state"] == 1 and sample["disabled"]
                and sample["off_requested"] and not sample["write_mask"]
                and not any(sample["applied_ticks"])
                and sample["raw_counts"] == origin["raw_counts"],
                "missing stationary IDLE endpoint")
        if abs(sample["end"] - origin["end"]) >= 100000:
            return
    raise ValueError("stationary interval shorter than 100 ms")


def estimate(path):
    expected, scale, arm, limit = geometry()
    rows, identity, digest = load(Path(path), expected)
    stationary(rows)
    stationary(rows[::-1])
    travel = [0.0] * 4
    x = y = yaw = 0.0
    for old, new in zip(rows, rows[1:]):
        dt = new["end"] - old["end"]
        cycles = new["cycle"] - old["cycle"]
        require(0 < dt <= 110000 and cycles > 0
                and new["release"] - old["release"] == cycles * 10000,
                "sample discontinuity")
        delta = [((b - a + 2**31) % 2**32) - 2**31 for a, b in
                 zip(old["raw_counts"], new["raw_counts"])]
        wheels = [n * step for n, step in zip(delta, scale, strict=True)]
        require(-2**31 not in delta and all(abs(d) <= limit * dt / 1e6
                                           for d in wheels), "encoder jump")
        for index, distance in enumerate(wheels):
            travel[index] += distance
        a, b, c, d = wheels
        forward = (a + b + c + d) / 4
        left = (-a + b + c - d) / 4
        turn = (-a + b - c + d) / (4 * arm)
        mid = yaw + turn / 2
        x += math.cos(mid) * forward - math.sin(mid) * left
        y += math.sin(mid) * forward + math.cos(mid) * left
        yaw += turn
    return dict(identity=identity, boot_id=str(rows[0]["boot_id"]),
                start_us=rows[0]["end"], end_us=rows[-1]["end"],
                samples=len(rows), records_sha256=digest,
                x_m=x, y_m=y, yaw_deg=math.degrees(yaw), wheel_m=travel)


def table(path, fields):
    data = path.read_bytes()
    rows = csv.DictReader(io.StringIO(data.decode("utf-8-sig")), strict=True)
    require(rows.fieldnames == fields, f"{path}: incorrect header")
    values = list(rows)
    require(values and all(None not in r and all(r.values()) for r in values),
            f"{path}: empty or incomplete rows")
    return values, hashlib.sha256(data).hexdigest()


def reference(path, row, track):
    points, digest = table(path, TRACE)
    previous = None
    total = Decimal(0)
    mode = row["mode"]
    for p in points:
        require(p["capture_id"] == row["capture_id"] and p["mode"] == mode
                and p["source"] == "external"
                and p["device_id"] == track["identity"]["device_id"]
                and p["boot_id"] == track["boot_id"], "reference mismatch")
        require(re.fullmatch(r"[1-9][0-9]{0,19}", p["end_us"])
                and re.fullmatch(r"-?(0|[1-9][0-9]{0,8})(\.[0-9]{1,18})?",
                                 p["value"]), "invalid reference number")
        t, value = int(p["end_us"]), Decimal(p["value"])
        if previous is None:
            require(t == track["start_us"], "reference start mismatch")
        else:
            require(t > previous[0], "reference time not increasing")
            move = value - previous[1]
            if mode == "turn":
                require(abs(move) < 180, "ambiguous reference turn")
            total += move
        previous = t, value
    require(previous[0] == track["end_us"], "reference end mismatch")
    return total, digest


def verify(plan):
    rows, plan_hash = table(plan, RUNS)
    jobs = {(mode, str(n)) for mode in AXES for n in range(1, 4)}
    require(len(rows) == 9 and {(r["mode"], r["trial"]) for r in rows} == jobs,
            "need three different trials per mode")
    ids, sources, tracks, bench = set(), set(), [], []
    for row in rows:
        for field in ("records", "reference"):
            src = Path(row[field])
            require(not src.is_absolute() and
                    (plan.parent / src).resolve().is_relative_to(
                        plan.parent.resolve()), "source outside plan folder")
        key = row["capture_id"]
        require(re.fullmatch(r"[A-Za-z0-9_-]{1,80}", key) and key not in ids,
                "bad or repeated capture ID")
        ids.add(key)
        track = estimate(plan.parent / row["records"])
        for prior in tracks:
            require(track["identity"] == prior["identity"], "device mismatch")
            if track["boot_id"] == prior["boot_id"]:
                require(track["start_us"] > prior["end_us"] or
                        track["end_us"] < prior["start_us"], "reused interval")
        external, sha = reference(plan.parent / row["reference"], row, track)
        for source in (sha, track["records_sha256"]):
            require(source not in sources, "reused source material")
            sources.add(source)
        mode = row["mode"]
        wheel = track[AXES[mode]]
        require(wheel > 0 and external > 0 and all(
            d * sign > 0 for d, sign in zip(track["wheel_m"], SIGNS[mode])),
            "wrong direction or no progress")
        bench.append(dict(mode=mode, trial=row["trial"],
                          external=format(external, "f"),
                          wheel=format(Decimal(str(wheel)), "f")))
        tracks.append(dict(track, **row, reference_sha256=sha))
    with redirect_stdout(sys.stderr):
        passed = check_t08(bench)
    return dict(t08_within_limits=passed, hardware_accepted=False,
                plan_sha256=plan_hash, tracks=tracks, t08=bench)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="action", required=True)
    sub.add_parser("template")
    sub.add_parser("estimate").add_argument("records", type=Path)
    verify_cmd = sub.add_parser("verify")
    verify_cmd.add_argument("plan", type=Path)
    verify_cmd.add_argument("--out", type=Path, required=True)
    args = cli.parse_args()
    if args.action == "template":
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow(RUNS)
        for mode in AXES:
            for trial in range(1, 4):
                key = f"{mode}-{trial}"
                writer.writerow([mode, trial, key, key + "/records.jsonl",
                                 key + "/reference.csv"])
        return 0
    if args.action == "estimate":
        print(json.dumps(dict(estimate(args.records), hardware_accepted=False),
                         indent=2, allow_nan=False))
        return 0
    out = args.out.resolve()
    require(not out.is_relative_to(ROOT.parent), "output must be outside repo")
    with localcontext() as ctx:
        ctx.prec = 64
        report = verify(args.plan)
    out.mkdir(parents=True)
    with (out / "T08.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, BENCH)
        writer.writeheader()
        writer.writerows(report["t08"])
    (out / "review.json").write_text(json.dumps(report, indent=2) + "\n",
                                    encoding="utf-8")
    print(json.dumps({k: report[k] for k in (
        "t08_within_limits", "hardware_accepted")}))
    return 0 if report["t08_within_limits"] else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, OSError, csv.Error) as exc:
        raise SystemExit(f"odometry: {exc}") from exc
