"""Replay recorded FB1 intervals through the two production C estimates."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess

import odometry as od
from odometry import require


def calibration(path, identity):
    raw = path.read_bytes()
    report = json.loads(raw, object_pairs_hook=od.unique,
                        parse_constant=od.reject_constant)
    mode = report["mode"]
    require(mode in ("static", "six") and report["status"] == "candidate"
            and report["commissioned"] is False, "need an IMU candidate")
    expected = report["identity"]
    kind = expected["imu_kind"]
    require(type(kind) is int and kind in (1, 2)
            and all(expected[k] == v for k, v in identity.items()),
            "candidate does not match the recorded device or firmware")
    values = report["candidate"]
    up = values["chip_up"]
    bias = values["chip_bias_radps"]
    require(isinstance(up, str) and re.fullmatch("[+-][xyz]", up)
            and isinstance(bias, list) and len(bias) == 3
            and all(type(x) in (int, float) and math.isfinite(x) for x in bias)
            and math.hypot(*bias) <= .12, "bad IMU axis or bias")
    mapping = values["body_xyz_from_chip"]
    if mode == "six":
        require(isinstance(mapping, list) and len(mapping) == 3
                and all(re.fullmatch("[+-][xyz]", a) for a in mapping)
                and mapping[2] == up, "inconsistent axis mapping")
        indices = [a[1] for a in mapping]
        parity = sum(a[0] == "-" for a in mapping) + sum(
            a > b for i, a in enumerate(indices) for b in indices[i+1:])
        require(set(indices) == set("xyz") and parity % 2 == 0,
                "not a right-handed axis mapping")
    else:
        require(mapping is None, "static candidate cannot identify all axes")
    return mode, kind, up, bias, hashlib.sha256(raw).hexdigest()


def endpoints(rows, kind, up, bias):
    """Pass chip signs exactly once. Leave IMU age and reuse to estimate.c."""
    index = "xyz".index(up[1])
    sign = 1 if up[0] == "+" else -1
    lines = [f"{sign * (index + 1)} {sign * bias[index]}\n"]
    deferred = set()
    last = pending = None
    for row in rows:
        if last:
            cycles = row["cycle"] - last["cycle"]
            require(cycles > 0 and row["release"] - last["release"]
                    == cycles * 10000, "non-contiguous control clock")
        require(row["imu_kind"] in (0, kind), "different IMU model")
        usable = (row["imu_kind"] == kind and row["imu_status"] == 0
                  and row["sensor_valid"] & 1 and row["imu_us"] > 0
                  and 0 <= row["tx_us"] - row["imu_us"] < 50000)
        current = usable and row["imu_us"] <= row["end"]
        chosen = row if current else pending
        if chosen and not current:
            deferred.add(row["end"])
        pending = row if usable and not current else None
        imu = chosen or row
        fields = (row["end"], *row["raw_counts"],
                  imu["imu_us"] if chosen else 0, imu["imu_seq"],
                  sign * imu["gyro"][index])
        lines.append(" ".join(map(str, fields)) + "\n")
        last = row
    return "".join(lines), deferred


def pose(x, y, angle):
    return dict(x_m=x, y_m=y, yaw_deg=math.degrees(angle))


def replay(records, imu, engine, trace=False):
    config = od.geometry()[0]
    rows, identity, digest = od.load(records, config)
    require(len(rows) > 1, "need at least two valid samples")
    mode, kind, up, bias, imu_digest = calibration(imu, identity)
    data, deferred = endpoints(rows, kind, up, bias)
    proc = subprocess.run([str(engine.resolve())], input=data, text=True,
                          stdout=subprocess.PIPE, timeout=60)
    lines = proc.stdout.splitlines()
    require(proc.returncode == 0 and len(lines) == len(rows),
            "C estimator rejected input, check encoder jumps and timestamps")
    compiled, revision = lines[0].split()
    require(compiled == config, "host build uses a different configuration")
    count = delayed = 0
    trajectory = []
    for line, row in zip(lines[1:], rows[1:], strict=True):
        flag, *parts = line.split()
        values = list(map(float, parts))
        require(flag in ("0", "1") and len(values) == 6
                and all(map(math.isfinite, values)), "invalid C result")
        count += int(flag)
        carried = flag == "1" and row["end"] in deferred
        delayed += int(carried)
        wheel, fused = pose(*values[:3]), pose(*values[3:])
        if trace:
            trajectory.append(dict(end_us=row["end"], imu_fused=flag == "1",
                                   deferred=carried,
                                   wheel=wheel, fused=fused))
    result = dict(status="offline_candidate", commissioned=False,
                  identity=identity, boot_id=str(rows[0]["boot_id"]),
                  records_sha256=digest, calibration_sha256=imu_digest,
                  host_git=revision, calibration_mode=mode, chip_up=up,
                  chip_bias_radps=bias, samples=len(rows),
                  start_us=rows[0]["end"], end_us=rows[-1]["end"],
                  fused_intervals=count, fallback_intervals=len(rows)-1-count,
                  deferred_intervals=delayed,
                  wheel=wheel, fused=fused)
    if trace:
        result["trajectory"] = trajectory
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path)
    parser.add_argument("--imu", required=True, type=Path)
    parser.add_argument("--engine", required=True, type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--trace", action="store_true")
    args = parser.parse_args()
    try:
        result = replay(args.records, args.imu, args.engine, args.trace)
        body = json.dumps(result, allow_nan=False, indent=2)
        if args.out:
            out = args.out.resolve()
            require(not out.is_relative_to(od.ROOT.parent),
                    "output must be outside the repository")
            with out.open("x", encoding="utf-8", newline="\n") as stream:
                stream.write(body + "\n")
        else:
            print(body)
    except (ValueError, TypeError, KeyError, OSError, ArithmeticError,
            subprocess.SubprocessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
