"""Reject ambiguous or unverified product inputs and verify boundary arithmetic."""
if not __debug__:
    raise RuntimeError("Configuration test requires enabled assertions")

from copy import deepcopy
from itertools import combinations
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


def reject(doc):
    try:
        validate(doc)
    except (ValueError, ValidationError):
        return
    raise AssertionError(f"unexpected acceptance: {doc}")


for field, value in [
    ("chassis.mode", "fixture"), ("chassis.mode", "chassis"),
    ("chassis.mode", "sil"), ("chassis.schema", 2),
    ("chassis.period_us", 10001), ("chassis.commissioned", True),
    ("chassis.control.max_duty", 1.01), ("chassis.control.ki", False),
    ("chassis.control.kp", 0), ("chassis.control.jerk_mps3", .1),
    ("chassis.control.max_feedback_mps", .12),
    ("calibration.meters_per_count", [.001] * 3), ("calibration.track_m", 0),
    ("calibration.imu_vertical_axis", 3), ("calibration.drive_ratio", 1),
    ("calibration.wheel_positions", ["FL", "FR", "RL", "RR"]),
    ("calibration.commissioned", True), ("calibration.commissioned", 0),
    ("calibration.encoder_sign", [1] * 4), ("board.led_pin", 0),
    ("board.flash_bytes", 8388608), ("board.i2c_hz", 400000),
    ("board.pwm_clock_hz", 20000000), ("board.sda_pin", 26),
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
print("PASS Observe, numeric limits, duplicate keys, 276 swaps + 276 overlaps")
