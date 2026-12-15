"""Generate the single uncommissioned V2 product profile, never a SIL profile."""
import argparse
import hashlib
import json
import math
import subprocess
from pathlib import Path

from jsonschema import Draft7Validator

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("board", "chassis", "calibration")
# Independently reviewed wiring and peripheral limits. Change with board review.
V2 = "1a99f36252f663eb401abf47a5416ff72de4de2507f3692f7bcbddbf7e26346c"


def decode(path):
    def unique(items):
        if len(items) != len(dict(items)):
            raise ValueError(f"{path}: duplicate key")
        return dict(items)

    def number(value):
        x = float(value)
        if not math.isfinite(x):
            raise ValueError(f"{path}: invalid number {value}")
        return x

    return json.loads(path.read_bytes(), object_pairs_hook=unique,
                      parse_float=number, parse_constant=number)


def digest(value):
    canonical = json.dumps(value, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode()).hexdigest()


def validate(inputs):
    for k in NAMES:
        schema = decode(ROOT / f"config/schemas/{k}.schema.json")
        Draft7Validator.check_schema(schema)
        Draft7Validator(schema).validate(inputs[k])
    b, cfg, cal = (inputs[k] for k in NAMES)
    pins = sum(b["motor_pins"], []) + [
        b[k] for k in b if k.endswith("_pin") or k.startswith("uart_")]
    if len(set(pins)) != len(pins) or set(pins) & set(range(22, 33)):
        raise ValueError("GPIO overlap or reserved pin")
    if digest(b) != V2:
        raise ValueError("unreviewed V2 wiring or resource change")
    if (cal["commissioned"] is not False or cfg["mode"] != "serial"
            or cfg["chassis"] != "mecanum_x"
            or any(v is not None for v in cal["wheel_positions"])):
        raise ValueError("invalid serial profile or unverified calibration")
    u = cfg["control"]
    if not all(math.isfinite(v) for v in u.values()):
        raise ValueError("non-finite control parameter")
    if u["serial_start_duty"] < u["serial_friction_duty"]:
        raise ValueError("serial starting duty below friction compensation")
    if u["max_feedback_mps"] <= u["wheel_mps"]:
        raise ValueError("invalid feedback envelope")
    rate = min(u["accel_mps2"], u["decel_mps2"])
    jerk = u["jerk_mps3"]
    a, j = round(rate * 1e12), round(jerk * 1e12)
    if a / 1e12 != rate or j / 1e12 != jerk:
        an, ad = rate.as_integer_ratio()
        jn, jd = jerk.as_integer_ratio()
        a, j = an * jd, jn * ad
    if not 0 < a * 200 <= 32 * j:
        raise ValueError("jerk limit exceeds planner history")


def vector(values):
    return "{" + ", ".join(map(str, values)) + "}"


def render(inputs, commit="unknown"):
    validate(inputs)
    b, cfg, cal = (inputs[k] for k in NAMES)
    u = cfg["control"]
    limits = vector(u[k] for k in ("linear_mps", "yaw_radps", "accel_mps2",
                                   "decel_mps2", "jerk_mps3"))
    board = ["#pragma once"]
    for key, val in b.items():
        if key == "soc":
            continue
        if key == "motor_pins":
            val = vector(map(vector, val))
        board.append(f"#define FB_{key.upper()} {val}")
    return {
        "fishbot/board_config.h": "\n".join(board) + "\n",
        "profile.h": f"""#pragma once
#include "fishbot/control.h"
#define FB_SOURCE_COMMIT "{commit}"
#define FB_CONFIG_SHA256 "{digest(inputs)}"
typedef char fb_period_check_t[FB_PERIOD_US == {cfg['period_us']} ? 1 : -1];
static const fb_calibration_t s_board_profile = {{
    .g = {{FB_{cfg['chassis'].upper()}, {cal['track_m']}, {cal['wheelbase_m']},
          {u['wheel_mps']}, {vector(cal['meters_per_count'])}}},
    .limits = {limits},
    .motor_sign = {vector(cal['motor_sign'])},
    .encoder_sign = {vector(cal['encoder_sign'])},
    .kp = {u['kp']}, .ki = {u['ki']},
    .serial_friction_duty = {u['serial_friction_duty']},
    .serial_speed_gain = {u['serial_speed_gain']},
    .serial_start_duty = {u['serial_start_duty']},
    .serial_trim_duty = {u['serial_trim_duty']},
    .serial_trim_per_s = {u['serial_trim_per_s']},
    .serial_dither_duty = {u['serial_dither_duty']},
    .max_duty = {u['max_duty']}, .max_feedback_mps = {u['max_feedback_mps']},
    .channel_mask = 15, .commissioned = false
}};
""",
        "mapping_profile.h": """#pragma once
#include "mapping.h"
/* Identity preserves socket order. It does not identify logical wheels. */
static const fb_wheel_map_t s_board_mapping = {
    .socket_of_wheel = {0, 1, 2, 3}, .verified = false
};
""",
        "profile.sha256": digest(inputs) + "\n",
    }


def read_inputs():
    return {k: decode(ROOT / f"config/{k}.json") for k in NAMES}


def generate(out):
    inputs = read_inputs()
    head = subprocess.run(["git", "rev-parse", "--verify", "HEAD"], cwd=ROOT,
                          text=True, capture_output=True)
    commit = head.stdout.strip() if head.returncode == 0 else "unknown"
    for name, body in render(inputs, commit).items():
        dest = out / name
        if not dest.exists() or dest.read_bytes() != body.encode():
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(body.encode())
    print("FishBot serial", digest(inputs))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    generate(parser.parse_args().out)
