"""Offline X-wheel checks for fixed-demand result.json + wire.jsonl trials.

Run with ten trial directories and --out /path/outside/repo/report.json.
--partial permits a subset but never marks an incomplete matrix as complete.
The input is decoded FB1 with host operation annotations, not raw bytes.
Results describe sampled socket feedback, never chassis travel or physical off.
"""
import argparse
from bisect import bisect_left
import hashlib
import json
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[2]
MASK = (1 << 32) - 1
ZERO = [0] * 4
DIRECTIONS = {
    (20, 0, 0): "forward", (-20, 0, 0): "reverse",
    (0, 20, 0): "left", (0, -20, 0): "right",
    (0, 0, 102): "ccw", (0, 0, -102): "cw",
    (14, 14, 0): "forward_left", (14, -14, 0): "forward_right",
    (-14, 14, 0): "reverse_left", (-14, -14, 0): "reverse_right",
}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def unique(items):
    obj = dict(items)
    require(len(obj) == len(items), "duplicate JSON field")
    return obj


def profile():
    folder = ROOT / "config"
    config = {name: json.loads((folder / f"{name}.json").read_bytes())
              for name in ("board", "calibration", "chassis")}
    packed = json.dumps(config, sort_keys=True, separators=(",", ":"))
    require(config["chassis"]["chassis"] == "mecanum_x", "expected X wheels")
    return config, hashlib.sha256(packed.encode()).hexdigest()


def numbers(values, length, low, high):
    return (type(values) is list and len(values) == length and
            all(type(v) is int and low <= v <= high for v in values))


def session(rows, command, commit, profile_hash):
    """Require one source from the first received frame through final IDLE."""
    frames = [r for r in rows if "kind" in r]
    require(frames and all(("kind" in r) != ("op" in r) for r in rows),
            "missing frame or ambiguous host command")
    boot = frames[0]["boot_id"]
    require(type(boot) is int and 0 < boot < 2**64, "bad boot ID")
    for r in frames:
        require(r["kind"] in ("sample", "identity", "health", "event")
                and r["boot_id"] == boot and r["quality"] == []
                and not r["frame_gap"] and r["segment"] == frames[0]["segment"],
                "invalid frame or session change")
    for a, b in zip(frames, frames[1:]):
        require(b["frame_seq"] == (a["frame_seq"] + 1) & MASK
                and b["tx_us"] > a["tx_us"], "frame gap or clock reversal")
    ids = [f for f in frames if f["kind"] == "identity"]
    require(ids and re.fullmatch("[0-9a-f]{40}", commit) and int(commit, 16),
            "missing identity or unknown firmware")
    device = ids[0]["device_id"]
    require(re.fullmatch("[0-9a-f]{32}", device) and int(device, 16)
            and all(r["device_id"] == device and r["git"] == commit
                    and r["config"] == profile_hash and r["mode"] == 1
                    and r["board"] == "4WD V2" and r["period_us"] == 10000
                    for r in ids), "device, firmware or profile mismatch")
    health = [f for f in frames if f["kind"] == "health"]
    counters = ("missed", "overrun", "timing_faults", "faults", "off_failures",
                "driver_off_failures", "samples_dropped")
    require(health and all(not r[k] for r in health for k in counters),
            "missing health or control fault")
    losses = [h["events_dropped"] for h in health]
    require(len(losses) >= 2 and numbers(losses, len(losses), 0, MASK)
            and all(a <= b for a, b in zip(losses, losses[1:])),
            "missing or decreasing events_dropped counter")
    drops = dict(initial=losses[0], final=losses[-1],
                 added=losses[-1] - losses[0], saturated=losses[-1] == MASK,
                 first_tx_us=health[0]["tx_us"], last_tx_us=health[-1]["tx_us"])

    ops = [(i, r) for i, r in enumerate(rows) if "op" in r]
    require(len(ops) >= 3 and [r["op"] for _, r in ops] ==
            [1] + [2] * (len(ops) - 2) + [3], "expected ARM, DRIVE+, STOP")
    for k, (i, r) in enumerate(ops):
        require(type(r["op"]) is int and numbers(r["goal"], 3, -102, 102) and
                r["goal"] == (command if r["op"] == 2 else [0, 0, 0]),
                "mixed or mismatched targets")
        if r["op"] != 3:
            require(i and rows[i-1].get("kind") == "sample"
                    and r["cycle"] == rows[i-1]["cycle"]
                    and rows[i-1]["state"] in ((1,) if not k else (2, 3)),
                    "command does not echo its sample")
    arm, drive, stop = (ops[i][0] for i in (0, 1, -1))
    samples = [r for r in frames if r["kind"] == "sample"]
    for r in samples:
        require(numbers(r["raw_counts"], 4, 0, MASK)
                and numbers(r["applied_ticks"], 4, -500, 500)
                and r["boot"] == 3 and r["raw_valid"] == r["valid"] == 15
                and r["fresh"] and r["commit_valid"] and r["odom_valid"]
                and not (r["off_failed"] or r["timing_failed"]
                         or r["off_failed_mask"] or r["write_failed_mask"]),
                "invalid encoder or output sample")
        if r["state"] == 3:
            require(r["write_mask"] == 15 and not r["reason"]
                    and not r["disabled"], "invalid RUN output")
        else:
            require(r["disabled"] and not r["write_mask"]
                    and r["applied_ticks"] == ZERO, "output outside RUN")
    for a, b in zip(samples, samples[1:]):
        require(0 < b["end"] - a["end"] <= 110000 and b["cycle"] > a["cycle"],
                "sample discontinuity")

    def section(start, end):
        return [r for r in rows[start:end] if r.get("kind") == "sample"]

    pre = section(0, drive)
    active = section(drive, stop)
    final = section(stop, None)
    require(all(s["state"] == 1 for s in section(0, arm))
            and pre[-1]["state"] == 2 and pre[-1]["permitted"]
            and re.fullmatch("1+2+", "".join(str(s["state"]) for s in pre))
            and pre[0]["raw_counts"] == pre[-1]["raw_counts"],
            "unexpected startup")
    first = next((i for i, s in enumerate(active) if s["state"] == 3), None)
    require(first is not None and all(s["state"] == 2 for s in active[:first])
            and all(s["state"] == 3 and s["permitted"] for s in active[first:]),
            "missing or interrupted RUN")
    require([s["cycle"] for s in [pre[-1], *active]]
            == [op["cycle"] for _, op in ops[1:-1]],
            "missing DRIVE renewal")
    # STOP may cross an already transmitted RUN frame. Exclude this from
    # speed scoring but retain it when inspecting the actual peak outputs.
    states = "".join(str(s["state"]) for s in final)
    require(re.fullmatch("3?4*1+", states) and final[-1]["reason"] == 1
            and all(s["raw_counts"] == final[-1]["raw_counts"]
                    for s in final if s["state"] == 1)
            and not final[-1]["permitted"]
            and rows[stop]["cycle"] == active[-1]["cycle"],
            "missing STOP or final IDLE")
    return device, boot, samples, active[first:], drops


def wheel(samples, run, start, target, index, config):
    """Use signed, modulo-32 counter increments, never unsigned endpoints."""
    cal = config["calibration"]
    scale = cal["meters_per_count"][index] * 1000
    sign = cal["encoder_sign"][index]
    motor = cal["motor_sign"][index]
    limit = config["chassis"]["control"]["max_feedback_mps"] * 1000
    ticks = [s["applied_ticks"][index] for s in samples]
    counts = [0]
    total = 0
    for a, b in zip(samples, samples[1:]):
        step = (b["raw_counts"][index] - a["raw_counts"][index]) & MASK
        step = step if step < 2**31 else step - 2**32
        require(abs(step) * scale * 1e6 <= limit * (b["end"] - a["end"]),
                "implausible encoder jump")
        counts.append(counts[-1] + sign * step)
        total += abs(step)
    peak = max(map(abs, ticks))
    issues = []
    result = dict(socket=index+1, target_mm_s=target, peak_ticks=peak,
                  net_counts=counts[-1], peak_abs_counts=max(map(abs, counts)),
                  travel_counts=total, issues=issues)
    if not target:
        if peak:
            issues.append("nonzero_output")
        if total:
            issues.append("idle_wheel_motion")
        return result
    if not peak or any(t * motor * target < 0 for t in ticks):
        issues.append("output_direction")

    steady = run[start:]
    times = [s["end"] for s in steady]
    offset = samples.index(steady[0])
    pos = counts[offset:offset+len(steady)]
    direction = 1 if target > 0 else -1

    def speed(a, b):
        return (pos[b] - pos[a]) * scale * 1e6 / (times[b] - times[a])

    mean = speed(0, -1)
    windows = [direction * speed(i, bisect_left(times, t + 250000))
               for i, t in enumerate(times) if t + 250000 <= times[-1]]
    high = direction * pos[0]
    last, gap = times[0], 0
    for t, p in zip(times, pos):
        if direction * p > high:
            high, last = direction * p, t
        gap = max(gap, t - last)
    if mean * target <= 0:
        issues.append("encoder_direction")
    if abs(mean - target) > max(.2, .03 * abs(target)):
        issues.append("mean_error")
    if min(windows) <= 0 or gap >= 250000:
        issues.append("pause")
    result.update(mean_mm_s=mean, error_mm_s=mean-target,
                  window_count=len(windows), min_projected_mm_s=min(windows),
                  nonpositive_windows=sum(v <= 0 for v in windows),
                  max_no_progress_ms=gap/1000)
    return result


def analyze(path, config, profile_hash):
    wire = (path / "wire.jsonl").read_bytes()
    summary = (path / "result.json").read_bytes()
    result = json.loads(summary, object_pairs_hook=unique)
    rows = [json.loads(s, object_pairs_hook=unique) for s in wire.splitlines()]
    cmd = result["command"]
    require(numbers(cmd, 3, -102, 102) and tuple(cmd) in DIRECTIONS,
            "unexpected matrix demand")
    require(result["error"] == "" and result["last"] == [1, 1, True, ZERO],
            "aborted trial or inconsistent final state")
    device, boot, samples, run, drops = session(
        rows, cmd, result["commit"], profile_hash)
    times = [s["end"] for s in run]
    start = bisect_left(times, times[0] + 1000000)
    require(start < len(times) and times[-1] - times[start] >= 1000000
            and type(result["requested_ms"]) is int
            and abs(times[-1] - times[0] - 1000 * result["requested_ms"])
            <= 200000,
            "short or inconsistent trial")
    x, y, yaw = cmd
    cal = config["calibration"]
    turn = yaw * (cal["track_m"] + cal["wheelbase_m"]) / 2
    targets = [x-y-turn, x+y+turn, x+y-turn, x-y+turn]
    wheels = [wheel(samples, run, start, v, i, config)
              for i, v in enumerate(targets)]
    require(result["peaks"] == [w["peak_ticks"] for w in wheels]
            and result["change"] == [w["net_counts"] for w in wheels]
            and result["run_samples"] == sum(r["state"] == 3 for r in samples),
            "summary disagrees with wire data")
    moving = [w for w in wheels if w["target_mm_s"]]
    speeds = [abs(w["mean_mm_s"]) for w in moving]
    spread = max(speeds) - min(speeds)
    spread_ok = spread <= max(.3, .03 * max(map(abs, targets)))
    return dict(name=path.name, device_id=device, boot_id=str(boot),
                commit=result["commit"], config=profile_hash, command=cmd,
                direction=DIRECTIONS[tuple(cmd)], active_samples=len(run),
                active_spread_mm_s=spread, spread_ok=spread_ok, wheels=wheels,
                max_error_mm_s=max(abs(w["error_mm_s"]) for w in moving),
                wire_sha256=hashlib.sha256(wire).hexdigest(),
                result_sha256=hashlib.sha256(summary).hexdigest(),
                events_dropped=drops,
                meets_goals=spread_ok and not drops["added"]
                and not drops["saturated"]
                and not any(w["issues"] for w in wheels))


def evaluate(paths):
    config, fingerprint = profile()
    runs = [analyze(p, config, fingerprint) for p in paths]
    require(len({(s["device_id"], s["commit"]) for s in runs}) == 1,
            "different devices or firmware")
    require(len({s["wire_sha256"] for s in runs}) == len(runs),
            "duplicate recording")
    missing = sorted(set(DIRECTIONS.values()) - {r["direction"] for r in runs})
    # Counts persist across directions. Never sum the same history ten times.
    events = {r["name"]: r["events_dropped"] for r in runs}
    require(len(events) == len(runs), "ambiguous trial names")
    return dict(scope="suspended_wheel_feedback_only", hardware_accepted=False,
                complete=not missing, missing=missing, runs=runs,
                events_dropped=events,
                meets_goals=all(r["meets_goals"] for r in runs))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--partial", action="store_true")
    args = parser.parse_args()
    try:
        require(not args.out.resolve().is_relative_to(ROOT.parent),
                "output must be outside the checkout")
        report = evaluate(args.trials)
        with args.out.open("x", encoding="utf-8") as f:
            json.dump(report, f, indent=2, allow_nan=False)
            f.write("\n")
    except (OSError, ValueError, TypeError, KeyError, IndexError) as error:
        parser.error(str(error))
    for name, d in report["events_dropped"].items():
        print(f"{name} events_dropped {d['initial']} -> {d['final']} "
              f"(+{d['added']}, saturated={d['saturated']})")
    print(f"{len(report['runs'])} wheel trials, missing={report['missing']}, "
          f"meets_goals={report['meets_goals']}")
    return 0 if report["meets_goals"] and (
        report["complete"] or args.partial) else 1


if __name__ == "__main__":
    raise SystemExit(main())
