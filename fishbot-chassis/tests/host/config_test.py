"""Reject ambiguous or unverified product inputs and verify boundary arithmetic."""
if not __debug__:
    raise RuntimeError("Configuration test requires enabled assertions")

from copy import deepcopy
from itertools import combinations
import math
from pathlib import Path
import sys
import tempfile

from jsonschema import ValidationError

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from configure import decode, read_inputs, render, validate

source = read_inputs()
expected = render(source)
assert render(deepcopy(source)) == expected
assert ".commissioned = false" in expected["profile.h"]
assert ".verified = false" in expected["mapping_profile.h"]
assert ".g = {FB_MECANUM_X," in expected["profile.h"]

# FishROS counts already include both edges on both encoder channels.
cal = source["calibration"]
step = math.floor(math.tau * .024 * 1e9 / (45 * 44)) / 1e9
assert step == .000076159 and cal["meters_per_count"] == [step] * 4
assert (cal["track_m"], cal["wheelbase_m"]) == (.177, .216)
control = source["chassis"]["control"]
assert control["linear_mps"] == control["wheel_mps"] == .311
arm = (cal["track_m"] + cal["wheelbase_m"]) / 2
assert control["yaw_radps"] == math.floor(.311 / arm * 1e6) / 1e6
assert control["accel_mps2"] == control["decel_mps2"] == 2.5
assert control["jerk_mps3"] == 170
assert (control["kp"], control["ki"], control["max_duty"]) == (.6, 1.5, 1.)
assert control["max_feedback_mps"] == 1.5
serial = ("serial_friction_duty", "serial_speed_gain", "serial_start_duty")
assert tuple(control[k] for k in serial) == (.215, 1.1, .38)
trim = {"serial_trim_duty": .1, "serial_trim_per_s": 2.,
        "serial_dither_duty": .15}
assert tuple(control[k] for k in trim) == (.022, .60, .08)
for k in (*serial, *trim):
    assert f".{k} = {control[k]}," in expected["profile.h"]
board = source["board"]
assert board["pwm_clock_hz"] == 500 * board["pwm_hz"] == 500000

# The previous cap remains selectable. Raising it grants no permission.
for limit in (.15, .151, math.nextafter(1., 0.), 1.):
    doc = deepcopy(source)
    doc["chassis"]["control"]["max_duty"] = limit
    result = render(doc)
    assert f".max_duty = {limit}," in result["profile.h"]
    assert ".commissioned = false" in result["profile.h"]
    assert result["mapping_profile.h"] == expected["mapping_profile.h"]
    if limit < 1:
        assert result["profile.sha256"] != expected["profile.sha256"]


def reject(doc):
    try:
        validate(doc)
    except (ValueError, ValidationError):
        return
    raise AssertionError(f"unexpected acceptance: {doc}")


for k in (*serial, *trim):
    doc = deepcopy(source)
    del doc["chassis"]["control"][k]
    reject(doc)
    upper = (100 if k == "serial_speed_gain"
             else math.nextafter(trim.get(k, 1.), math.inf))
    for v in (True, None, -.001, math.nan, math.inf, -math.inf, upper):
        doc["chassis"]["control"][k] = v
        reject(doc)
    doc["chassis"]["control"][k] = control[k] + .01
    assert render(doc)["profile.sha256"] != expected["profile.sha256"]

for k, maximum in trim.items():
    for value in (0., maximum):
        doc = deepcopy(source)
        doc["chassis"]["control"][k] = value
        result = render(doc)
        assert f".{k} = {value}," in result["profile.h"]
        assert result["profile.sha256"] != expected["profile.sha256"]

for duty, gain in ((0., 0.), (1., math.nextafter(100., 0.))):
    doc = deepcopy(source)
    doc["chassis"]["control"].update(zip(serial, (duty, gain, duty)))
    validate(doc)

for key, direction in (("serial_start_duty", 0.), ("serial_friction_duty", 1.)):
    doc = deepcopy(source)
    doc["chassis"]["control"].update(serial_start_duty=.5,
                                      serial_friction_duty=.5)
    doc["chassis"]["control"][key] = math.nextafter(.5, direction)
    reject(doc)

for field, value in [
    ("chassis.mode", "observe"), ("chassis.mode", "fixture"),
    ("chassis.mode", "chassis"),
    ("chassis.mode", "sil"), ("chassis.schema", 2),
    ("chassis.chassis", "differential"), ("chassis.chassis", "mecanum_o"),
    ("chassis.period_us", 10001), ("chassis.commissioned", True),
    ("chassis.control.max_duty", 1.01), ("chassis.control.ki", False),
    ("chassis.control.max_duty", math.nextafter(1., math.inf)),
    ("chassis.control.max_duty", 0), ("chassis.control.max_duty", -.01),
    ("chassis.control.max_duty", True),
    ("chassis.control.kp", 0), ("chassis.control.jerk_mps3", .1),
    ("chassis.control.max_feedback_mps", .12),
    ("chassis.control.linear_mps", .312), ("chassis.control.wheel_mps", .312),
    ("chassis.control.yaw_radps", 1.582698),
    ("calibration.meters_per_count", [.001] * 3), ("calibration.track_m", 0),
    ("calibration.track_m", .36), ("calibration.track_m", .176),
    ("calibration.track_m", .216), ("calibration.wheelbase_m", .177),
    ("calibration.meters_per_count", [.000103133] * 4),
    ("calibration.meters_per_count", [step] * 3 + [step / 4]),
    ("calibration.imu_vertical_axis", 3), ("calibration.drive_ratio", 1),
    ("calibration.wheel_positions", ["FL", "FR", "RL", "RR"]),
    ("calibration.commissioned", True), ("calibration.commissioned", 0),
    ("calibration.encoder_sign", [1] * 4), ("board.led_pin", 0),
    ("board.flash_bytes", 8388608), ("board.i2c_hz", 400000),
    ("board.pwm_clock_hz", 20000000), ("board.sda_pin", 26),
    ("board.pwm_hz", 20000), ("board.pwm_clock_hz", 10000000),
    ("chassis.simulation", {}), ("chassis.control", None),
]:
    doc = deepcopy(source)
    parent = doc
    path = field.split(".")
    for k in path[:-1]:
        parent = parent[k]
    parent[path[-1]] = value
    reject(doc)

for a, j in ((.1615, 1.009375), (.2187, 2.187), (.56, 8)):
    doc = deepcopy(source)
    doc["chassis"]["control"].update(accel_mps2=a, decel_mps2=1, jerk_mps3=j)
    assert render(doc) != expected
    if a == .1615:
        doc["chassis"]["control"]["accel_mps2"] += 1e-12
        reject(doc)

with tempfile.TemporaryDirectory() as name:
    path = Path(name) / "bad.json"
    for data in ('{"x":1,"x":2}', '1e500', 'NaN', 'Infinity'):
        path.write_text(data)
        try:
            decode(path)
        except ValueError:
            continue
        raise AssertionError(data)

wires = [(i, j) for i in range(4) for j in range(4)]
wires.extend((None, k) for k in ["sda_pin", "scl_pin", "adc_pin", "trig_pin",
                                   "echo_pin", "led_pin", "uart_tx", "uart_rx"])
for (i, j), (x, y) in combinations(wires, 2):
    doc = deepcopy(source)
    board = doc["board"]
    a = board if i is None else board["motor_pins"][i]
    b = board if x is None else board["motor_pins"][x]
    a[j], b[y] = b[y], a[j]
    reject(doc)
    b[y] = a[j]
    reject(doc)
print("PASS serial, numeric limits, duplicate keys, 276 swaps + 276 overlaps")
