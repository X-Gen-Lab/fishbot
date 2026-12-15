"""Generate the Host-only synthetic plant constants, never a device profile."""
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
from configure import decode

# The same plant must remain drivable with the frozen 15% controller.
BASELINE_DUTY = .15


def render(data, max_duty):
    fields = {"sonar_offset_m", "gyro_bias_radps", "tau_s", "gain_mps", "deadband"}
    if set(data) != fields or not isinstance(data["tau_s"], list) or len(data["tau_s"]) != 4:
        raise ValueError("Invalid plant parameters or motor count")
    tau = data["tau_s"]
    values = [data[key] for key in fields - {"tau_s"}] + tau
    if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError("Expected finite model values")
    if not (all(1e-8 <= t < 1 for t in tau) and .001 <= data["gain_mps"] <= 20
            and 0 <= data["deadband"] < BASELINE_DUTY
            and data["deadband"] < max_duty <= 1
            and abs(data["gyro_bias_radps"]) <= 1 and 0 <= data["sonar_offset_m"] <= 1):
        raise ValueError("Inconsistent plant parameters")
    return f"""#ifndef FISHBOT_MODEL_H
#define FISHBOT_MODEL_H
#ifdef ESP_PLATFORM
#error "Synthetic plant is restricted to Host tests"
#endif
#define FB_SONAR_OFFSET ({data['sonar_offset_m']})
#define FB_MODEL_BIAS ({data['gyro_bias_radps']})
#define FB_MODEL_GAIN ({data['gain_mps']})
#define FB_MODEL_DEADBAND ({data['deadband']})
#define FB_BASELINE_DUTY ({BASELINE_DUTY})
static const double s_model_tau[4] = {{{', '.join(map(str, tau))}}};
#endif
"""


def check_invalid(data, max_duty):
    cases = [
        ("deadband", max_duty), ("deadband", BASELINE_DUTY),
        ("deadband", .2), ("deadband", -1),
        ("tau_s", [.1, .1, .1, 0]), ("tau_s", [.1] * 3),
        ("tau_s", [.1, .1, .1, -1]), ("tau_s", [.1, .1, .1, math.nan]),
        ("gain_mps", False), ("gain_mps", math.inf), ("gain_mps", 0),
        ("commissioned", True), ("gyro_bias_radps", 2), ("sonar_offset_m", -1),
    ]
    for key, bad in cases:
        try:
            render(dict(data, **{key: bad}), max_duty)
        except ValueError:
            continue
        raise AssertionError(f"Accepted {key}={bad}")
    print("PASS rejected invalid model inputs", len(cases))


if __name__ == "__main__":
    model = decode(Path(__file__).with_name("model.json"))
    limit = decode(ROOT / "config/chassis.json")["control"]["max_duty"]
    header = render(model, limit)
    if sys.argv[1] == "--check":
        check_invalid(model, limit)
    else:
        Path(sys.argv[1]).write_bytes(header.encode())
