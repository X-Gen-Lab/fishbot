"""Schedule inputs and verify traces. Dynamics, control and estimation live in C."""
import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import statistics
import subprocess
import time

HERE = Path(__file__).resolve().parent
CASES = frozenset(
    "straight turn curve strafe combined ramp retarget reverse stop saturation "
    "low_speed stall load slip sensor_loss delay disconnect stale overrun "
    "combined_fault partial_write withdraw encoder duplicate slow_commit estop silence".split()
)

EVENTS = ("none stall load slip sensors disconnect stale miss multiple write "
          "cancel encoder reconnect rearm duplicate slow emergency silence brake").split()
AT = 180


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check_metrics(name, case, result, resolution):
    position = result["peak_position_error_m"]
    if name == "slip":
        require(position > .005, "slip did not separate truth and odometry")
    elif "latch" not in case:
        require(position < .035 and result["peak_yaw_error_rad"] < .08, f"{name}: pose error")
    if name == "straight":
        require(max(result["encoder_mae_mps"], result["steady_mae_mps"]) <= resolution and
                result["settling_s"] <= 2.8 and result["overshoot_mps"] <= resolution,
                f"straight: step metrics {result}")


def schedule(cfg, case):
    seed, steps = cfg["seed"], cfg["steps"]
    yield f'{seed} {int(case.get("x", False))} {steps} {case.get("jitter_us", 0)} {case.get("latency_ticks", 0)}'
    for n in range(steps):
        vx, vy, wz = case.get("cmd", [.10, 0, 0])
        profile = case.get("profile")
        if profile == "ramp":
            vx *= min(1, n / 180)
        elif profile == "sine":
            vy = .025 * math.sin(.02 * n)
            wz = .06 * math.cos(.03 * n)
        elif profile == "stop" and n >= AT:
            vx = 0.
        elif profile == "reverse" and n >= AT:
            vx = -vx
        event = case.get("event", "none")
        duration = 100 if event in {"brake", "load", "slip", "sensors", "stall", "silence"} else 1
        active = event if AT <= n < AT + duration else "none"
        if event == "disconnect":
            if n == 270:
                active = "reconnect"
            if n == 350:
                active = "rearm"
        yield f"{vx} {vy} {wz} {EVENTS.index(active)}"


def verify_schedule(case, rows, check, duty_limit):
    """Observe actual port inputs and MCU acceptance, independent of event IDs."""
    delay = case.get("latency_ticks", 0)
    event = case.get("event")
    for n, r in enumerate(rows):
        active = event if n == AT or (AT < n < AT + 100 and event in
                 {"brake", "load", "slip", "sensors", "stall", "silence"}) else None
        combined = active == "multiple"
        check(r["state"] in {1, 2, 3, 4, 5}, f"invalid state at {n}")
        check(all(math.isfinite(v) or (k == "range_m" and r["sonar"] != 0)
                  for k, v in r.items()), f"non-finite value at {n}")
        release = 1000000 + (n + 1) * 10000
        check(r["release_us"] == release <= r["start_us"] == r["us"] - 20,
              f"wrong release or sample time {n}")
        check(r["valid"] == (11 if active == "encoder" else 15), f"invalid mask {n}")
        check(r["disabled"] in {0, 1}, f"invalid shutdown status {n}")
        if r["state"] != 3:
            check(r["off_calls"] > (rows[n-1]["off_calls"] if n else 0),
                  f"no shutdown attempt {n}")
            if not combined:
                check(r["disabled"] == 1 and all(r[f"u{i}"] == 0 for i in range(4)),
                      f"unexpected actuator output {n}")
        else:
            check(r["mask"] == 15 and not r["disabled"] and r["arm_epoch"] > 0,
                  f"partial RUN transaction {n}")
            check(r["commit_us"] == 4 * r["cost"], f"lost output duration {n}")
            check(all(abs(r[f"d{i}"]) <= duty_limit and r[f"d{i}"] == r[f"u{i}"]
                      for i in range(4)), f"unconfirmed duty {n}")
        if r["state"] in {1, 4, 5}:
            check(not r["arm_epoch"], f"retained grant {n}")
        if active in {"encoder", "slow", "miss"}:
            check(not r["odom_valid"], f"valid stale estimate {n}")
        session = 1 if event != "disconnect" or n < AT else int(n >= 270) * 2
        expect = dict(session=session, enable=n == 12 or (n == 350 and session == 2),
                      mecanum=case.get("x", False), jitter=case.get("jitter_us", 0),
                      load={"brake": .65, "load": .35}.get(active, 0),
                      slip=.4 if active == "slip" else 0, stalled=active == "stall",
                      missed=active == "miss", emergency=active == "emergency",
                      invalid=4 if active == "encoder" else 0,
                      fail_write=3 if combined or active == "write" else 0,
                      cancel_after=2 if active == "cancel" else 0,
                      off_failure=combined, off_failed=combined,
                      off_failures=event == "multiple" and n >= AT,
                      cost=2700 if active == "slow" else 15)
        if active in {"multiple", "sensors"}:
            check(r["imu"] == 2 and r["sonar"] == 3 and not r["fused"] and
                  r["imu_seq"] == rows[n-1]["imu_seq"] and
                  r["sonar_seq"] == rows[n-1]["sonar_seq"], f"sensor loss {n}")
        elif n:
            check(not r["imu"] and r["imu_seq"] == rows[n-1]["imu_seq"] + 1,
                  f"IMU recovery {n}")
        if event in {"multiple", "sensors"} and n == AT + (1 if event == "multiple" else 100):
            check(any(q["sonar_seq"] > rows[n-1]["sonar_seq"] and q["sonar"] == 0
                      for q in rows[n:n+11]), f"sonar recovery {n}")
        drive = (n >= 14 + delay and n % 4 == 2 and active != "silence"
                 or active in {"duplicate", "stale"})
        sent = n - delay
        if drive:
            x, y, w = case.get("cmd", (.1, 0, 0))
            profile = case.get("profile")
            if profile == "ramp":
                x *= min(1, sent / 180)
            if profile == "sine":
                y, w = .025 * math.sin(sent * .02), .06 * math.cos(sent * .03)
            if sent >= AT and profile in {"reverse", "stop"}:
                x = -x if profile == "reverse" else 0
            seq = rows[n-1]["accepted"] if active == "duplicate" else sent + 1
            expect.update(req_x=x, req_y=y, req_w=w, seq=seq, age=delay * 10000,
                          deadline=1000000 + sent * 10000 + (0 if active == "stale" else 150000))
            if r["state"] == 3:
                check(r["accepted"] == seq, f"unaccepted drive {n}")
        expect["drive"] = drive
        for key, value in expect.items():
            check(r[key] == value, f"step {n} {key}: {r[key]} != {value}")
    if event in {"multiple", "write"}:
        check(all(r["first_mask"] == 3 for r in rows[AT:]), "lost commit progress")
    if event in {"miss", "slow"}:
        check(all(r["timing_faults"] >= 1 for r in rows[AT:]), "lost timing fault")


def evaluate(name, case, rows, resolution, duty_limit):
    def check(ok, message):
        require(ok, f"{name}: {message}")

    def state(row):
        return int(row["state"])

    verify_schedule(case, rows, check, duty_limit)
    check(all(state(r) in (1, 2) and r["disabled"] for r in rows[:14]),
          "unsafe boot or handshake")
    check(all(a["clock_us"] <= b["us"] <= b["clock_us"] for a, b in zip(rows, rows[1:])),
          "time regression")
    check(all(not r["fused"] or r["odom_valid"] for r in rows), "invalid fused status")
    check(state(rows[AT-1]) == 3, "did not reach RUN")
    check(all(r["var_yaw"] > 0 and math.isfinite(r["var_yaw"]) for r in rows[1:]),
          "missing uncertainty")
    if "latch" in case:
        t = next((i for i, r in enumerate(rows) if state(r) == 5), -1)
        check(AT <= t <= AT + (30 if name == "stall" else 0), "late or absent fault")
        check(all(r["reason"] == case["latch"] and state(r) == 5 and r["faults"] == 1
                  for r in rows[t:]), "first fault or latch lost")
        check(all(r["disabled"] for r in rows[t+1:]), "failed to retry off")
        if name in ("combined_fault", "partial_write"):
            check(rows[t]["mask"] == 3 and rows[t]["disabled"] == (name == "partial_write"),
                  "unexpected partial commit")
        else:
            check(rows[t]["disabled"], "not disabled at fault")
        if name == "slow_commit":
            check(rows[t]["mask"] == 15 and rows[t]["elapsed_us"] >= 10000,
                  "missing deadline after fourth write")
        if name == "overrun":
            check(rows[t]["mask"] == 0, "output issued after missed release")
    elif "stop" in case:
        t = next((i for i, r in enumerate(rows) if state(r) == 4), -1)
        check(AT <= t <= AT + (15 if name == "silence" else 0), "missed stop")
        check(rows[t]["reason"] == case["stop"] and rows[t]["disabled"], "wrong stop")
        until = 350 if name == "disconnect" else len(rows)
        check(all(r["disabled"] and state(r) in (1, 4) for r in rows[t:until]),
              "implicit restart or spurious fault")
        if name == "disconnect":
            check(state(rows[350]) == 2 and state(rows[-1]) == 3, "explicit rearm failed")
        if name == "withdraw":
            check(rows[t]["mask"] == 3, "did not interrupt third write")
    else:
        check(all(state(r) == 3 for r in rows[30:]), "unexpected loss of permission")
        if name == "sensor_loss":
            check(all(not r["fused"] and r["imu"] and r["sonar"] for r in rows[AT:AT+100])
                  and rows[AT+101]["fused"], "missing gyro fallback or recovery")
        if name == "stop":
            check(all(r["t0"] == r["u0"] == 0 for r in rows[AT+60:]), "stop incomplete")
        if name == "reverse":
            check(rows[-1]["vx"] < -.08, "no reversal")
        if name == "turn":
            check(rows[-1]["yaw"] > 1.5 and
                  max(math.hypot(r["x"], r["y"]) for r in rows) < .015,
                  "expected rotation in place")
        if name == "strafe":
            check(rows[-1]["y"] > .35 and abs(rows[-1]["x"]) < .02, "no strafe")
        if name in {"straight", "curve", "ramp", "combined", "load", "delay", "retarget"}:
            check(rows[-1]["x"] > .15, "insufficient motion")
        if name == "straight":
            check(abs(rows[-1]["y"]) < .015 and abs(rows[-1]["yaw"]) < .02,
                  "uncommanded lateral motion")
        if name == "curve":
            check(rows[-1]["y"] > .15 and 1 < rows[-1]["yaw"] < 2,
                  "expected positive arc")
        if name == "combined":
            check(rows[-1]["y"] > .16 and rows[-1]["yaw"] > .6 and
                  rows[-1]["t0"] < 0 < rows[-1]["t1"], "expected mixed wheel signs")
        if name == "ramp":
            check(0 < rows[60]["t0"] < .04 < rows[130]["t0"] < .08 and
                  rows[220]["t0"] == .1, "expected rising target")
        if name == "retarget":
            for key in ("body_vy", "body_wz"):
                check(min(r[key] for r in rows) < -.01 and max(r[key] for r in rows) > .01,
                      "expected lateral and angular reversals")
        if name == "low_speed":
            check(.02 < rows[-1]["x"] < .07 and rows[-1]["t0"] == .012 and
                  {r["w0"] for r in rows[200:]} == {resolution, 2 * resolution},
                  "encoder quantization")
        if name == "load":
            before = statistics.mean(r["body_vx"] for r in rows[AT-30:AT])
            loaded = statistics.mean(r["body_vx"] for r in rows[AT:AT+30])
            check(loaded < before * .94 and rows[-1]["body_vx"] > .09,
                  "missing load response or recovery")
        if name == "delay":
            check(next(n for n, r in enumerate(rows) if state(r) == 3) == 22 and
                  any(b["us"] - a["us"] != 10000 for a, b in zip(rows, rows[1:])),
                  "missing transport delay or sample jitter")

    active = [r for r in rows if state(r) == 3]
    errors = [abs(r[f"t{i}"] - r[f"w{i}"]) for r in active for i in range(4)]
    estimate = max(math.hypot(r["x"] - r["est_x"], r["y"] - r["est_y"]) for r in rows)
    yaw = max(abs(math.remainder(r["yaw"] - r["est_yaw"], 2*math.pi)) for r in rows)
    timeline = [[n, int(r["state"]), int(r["reason"]), int(r["disabled"])]
                for n, r in enumerate(rows) if not n or any(
                    rows[n-1][k] != r[k] for k in ("state", "reason", "disabled", "imu"))]
    result = dict(wheel_mae_mps=statistics.mean(errors), peak_position_error_m=estimate,
                  peak_yaw_error_rad=yaw, timeline=timeline)
    if name == "saturation":
        peaks = [max(abs(r[f"d{i}"]) for r in rows[AT:AT+100]) for i in range(4)]
        final = [statistics.mean(r[f"w{i}"] for r in rows[-100:]) for i in range(4)]
        if duty_limit == .15:
            check(all(d == .15 for d in peaks), "saturation not exercised")
        else:
            check(all(d > .15 for d in peaks), "still capped at 15% under load")
            check(all(r[f"t{i}"] == .311 for r in rows[-100:] for i in range(4)),
                  "wheel speed target changed")
            check(all(abs(v - .311) <= .1 * .311 for v in final),
                  "wheel speed did not recover after unloading")
        result.update(
            duty_limit=duty_limit, peak_loaded_duty=peaks,
            unload_peak_mps=[max(r[f"w{i}"] for r in rows[AT+100:]) for i in range(4)],
            final_s_mean_mps=final)
    if name == "straight":
        averages = [statistics.mean(r["body_vx"] for r in rows[i-9:i+1])
                    for i in range(9, len(rows))]
        settled = (10 + max(i for i, v in enumerate(averages) if abs(v - .10) > .01) - 14) * .01
        overshoot = max(0, max(averages) - .1)
        encoder = statistics.mean(abs(r["vx"] - .1) for r in rows[314:])
        steady = statistics.mean(abs(r["body_vx"] - .1) for r in rows[314:])
        result.update(encoder_mae_mps=encoder, settling_s=settled, overshoot_mps=overshoot, steady_mae_mps=steady)
    check_metrics(name, case, result, resolution)
    return result


def read_trace(data):
    return [{k: float(v) for k, v in row.items()}
            for row in csv.DictReader(io.StringIO(data.decode()))]


def check_x_limits(runner, seed):
    """Check the analytic three-sample response to four oversized commands."""
    turn = .1965 * 1.582697
    mixed = tuple(.311 * v / .47325 for v in (.02675, .47325, .27675, .22325))
    for command, goal in (
        ((1, 0, 0), (.311,) * 4),
        ((0, -1, 0), (.311, -.311, -.311, .311)),
        ((0, 0, 2), (-turn, turn, -turn, turn)),
        ((.25, .125, .5), mixed),
    ):
        case = dict(cmd=command, x=True)
        cfg = dict(seed=seed, steps=64)
        inputs = ("\n".join(schedule(cfg, case)) + "\n").encode()
        run = subprocess.run([runner], input=inputs, capture_output=True, check=True)
        rows = read_trace(run.stdout)
        require(len(rows) == cfg["steps"], "short X limits trace")
        verify_schedule(case, rows, require, 1.)
        peak = max(map(abs, goal))
        for tick, row in enumerate(rows[14:], 1):
            # 2.5 m/s² on a 10 ms grid, with two initial zero samples.
            ramp = sum(min(peak, max(0, tick-j) * .025) for j in range(3)) / 3
            require(row["state"] == 3 and all(
                abs(row[f"t{i}"] - ramp * v / peak) < 1e-10
                for i, v in enumerate(goal)), f"X limits {command} at step {tick}")
    print("PASS X translation, yaw and mixed wheel limits with three-sample ramp")


def check_limited(runner, out, cfg, resolution, current):
    """Retain the 15% X regression with identical inputs and a fresh process."""
    case = cfg["cases"]["saturation"]
    inputs = (out / "saturation.in").read_bytes()
    command = [runner, "--limit-15"]
    run = subprocess.run(command, input=inputs, capture_output=True, check=True)
    trace = run.stdout
    (out / "saturation_15.csv").write_bytes(trace)
    replay = subprocess.run(command, input=inputs, capture_output=True, check=True)
    require(replay.stdout == trace, "non-deterministic limited saturation")
    rows = read_trace(trace)
    require(len(rows) == cfg["steps"], "short limited saturation")
    result = evaluate("saturation", case, rows, resolution, .15)
    result["sha256"] = hashlib.sha256(trace).hexdigest()
    for other, limit in ((rows, 1.), (current, .15)):
        try:
            evaluate("saturation", case, other, resolution, limit)
        except ValueError:
            continue
        raise ValueError("interchanged 15% and 100% traces accepted")
    print("PASS X 15% saturation replay and cross-limit rejection")
    return result


def main(runner, out, baseline=False):
    out.mkdir(parents=True, exist_ok=True)
    config = (HERE / "scenarios.json").read_bytes()
    (out / "model.json").write_bytes((HERE / "model.json").read_bytes())
    cfg = json.loads(config)
    require(cfg["seed"] == 20261213 and cfg["steps"] == 520 and
            set(cfg["cases"]) == CASES, "SIL suite drift")
    # The original suite mixes skid steering and X rollers. Exercise every
    # original command and disturbance on the new product's X geometry too.
    resolution = .0103133 if baseline else .0076159
    duty_limit = .15 if baseline else 1.
    if not baseline:
        check_x_limits(runner, cfg["seed"])
        for case in cfg["cases"].values():
            case["x"] = True
        config = (json.dumps(cfg, indent=2) + "\n").encode()
    (out / "scenarios.json").write_bytes(config)
    results, samples, traces = {}, [], {}
    start = time.monotonic()
    for name, case in cfg["cases"].items():
        inputs = ("\n".join(schedule(cfg, case)) + "\n").encode()
        (out / f"{name}.in").write_bytes(inputs)
        run = subprocess.run([runner], input=inputs, capture_output=True)
        if run.returncode:
            raise RuntimeError(name + ": " + run.stderr.decode()[-2500:])
        timing_samples = list(map(int, run.stderr.splitlines()))
        require(len(timing_samples) == cfg["steps"], "short timing trace")
        samples.extend(timing_samples)
        trace = out / f"{name}.csv"
        trace.write_bytes(run.stdout)
        rows = read_trace(run.stdout)
        require(len(rows) == cfg["steps"], "short trace")
        replay = subprocess.run([runner], input=inputs, capture_output=True, check=True)
        require(replay.stdout == run.stdout, "non-deterministic replay: " + name)
        traces[name] = rows
        results[name] = evaluate(name, case, rows, resolution, duty_limit)
        results[name]["sha256"] = hashlib.sha256(run.stdout).hexdigest()
        print("PASS SIL", name, results[name]["timeline"])
    elapsed = time.monotonic() - start
    extra = {}
    if not baseline:
        extra["saturation_15"] = check_limited(
            runner, out, cfg, resolution, traces["saturation"])
    rejected = 0
    for name, case in cfg["cases"].items():
        for other, trace in traces.items():
            if name != other:
                try:
                    evaluate(name, case, trace, resolution, duty_limit)
                except ValueError:
                    rejected += 1
                else:
                    raise ValueError(f"{name}: accepted unrelated {other} trace")
    require(rejected == len(CASES) * (len(CASES) - 1), "missing mismatch tests")
    mutations = [
        ("straight", 12, "u1", .05),
        ("straight", 50, "release_us", 1),
        ("straight", 200, "mask", 3),
        ("straight", 480, "est_x", 10),
        ("encoder", AT, "odom_valid", 1),
        ("withdraw", AT, "arm_epoch", 2),
        ("combined_fault", AT+1, "off_failures", 0),
        ("partial_write", AT+1, "reason", 0),
        ("sensor_loss", AT, "fused", 1),
    ]
    for name, n, key, forged in mutations:
        rows = traces[name].copy()
        rows[n] = dict(rows[n], **{key: forged})
        try:
            evaluate(name, cfg["cases"][name], rows, resolution, duty_limit)
        except ValueError:
            continue
        raise ValueError(f"{name}: accepted forged {key} at {n}")
    print("PASS SIL forged traces rejected", len(mutations))
    print("PASS SIL mismatched straight trace rejected by all other scenarios")
    print("PASS SIL rejected ordered mismatches", rejected)
    samples.sort()
    timings = {f"p{p}_ns": samples[math.ceil(len(samples)*p/100)-1] for p in [50,95,99,100]}
    timings.update(steps=len(samples), deadline_misses=sum(t >= 10000000 for t in samples),
                   elapsed_s=elapsed, simulated_seconds_per_second=len(samples)*.01/elapsed)
    print("Host step + plant", timings)
    (out / "report.json").write_text(json.dumps(dict(
        host=timings, results=results, rejected_mismatches=rejected,
        rejected_mutations=len(mutations), repeats=2, **extra),
        indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runner", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--baseline", action="store_true")
    args = parser.parse_args()
    main(args.runner.resolve(), args.out.resolve(), args.baseline)
