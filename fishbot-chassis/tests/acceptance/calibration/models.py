"""WP05 v1 estimators. Keep all good samples, including outliers."""

import math
import statistics
from collections import Counter


class EvidenceGap(Exception):
    """Plausible data but not enough independent evidence to identify."""


def require(condition, why):
    if not condition:
        raise EvidenceGap(why)


SOCKETS = ("M1", "M2", "M3", "M4")
AXES = "xyz"
POSES = tuple(s + a for a in AXES for s in "+-")
NOMINAL_COUNTS = 1980  # Already quadrature-decoded.
UNITS = {
    "encoder": ("turns", "distance_m"),
    "imu": ("accel_mps2", "gyro_radps"),
    "voltage": ("reference_v",),
    "sonar": ("reference_mm",),
}
LIMITS = {
    "encoder": ("counts_per_turn_error", "distance_error_m"),
    "imu": ("accel_error_mps2", "gyro_error_radps", "noise_radps",
            "drift_radps"),
    "voltage": ("error_v",),
    "sonar": ("error_mm",),
}


def linear(x, y, *, origin=False):
    """OLS standard errors assume independent equal-variance noise."""
    x0 = 0 if origin else statistics.fmean(x)
    y0 = 0 if origin else statistics.fmean(y)
    xx = math.fsum((a - x0) ** 2 for a in x)
    require(xx > 0, "no input span")
    xy = math.fsum((a - x0) * (b - y0) for a, b in zip(x, y))
    slope = xy / xx
    intercept = y0 - slope * x0
    rss = math.fsum((b - slope * a - intercept)**2 for a, b in zip(x, y))
    variance = rss / (len(x) - (1 if origin else 2))
    se_slope = math.sqrt(variance / xx)
    se_offset = 0 if origin else math.sqrt(
        variance * (1 / len(x) + x0 * x0 / xx))
    return slope, intercept, se_slope, se_offset


def encoders(rows, params):
    candidate = {}
    errors = []
    nominal = 0
    for socket in SOCKETS:
        group = [r for r in rows if r["socket"] == socket]
        require({r["turns"] > 0 for r in group} == {True, False},
                f"{socket}: need both rotation directions")
        wheels = {r["wheel"] for r in group}
        require(len(wheels) == 1, f"{socket}: inconsistent position")
        turns = [r["turns"] for r in group]
        distance = [r["distance_m"] for r in group]
        ticks = []
        for r in group:
            delta = (r["end_count"] - r["start_count"]) % 2**32
            require(delta != 2**31, "ambiguous half-range count delta")
            ticks.append(delta if delta < 2**31 else delta - 2**32)
            require(r["turns"] * r["distance_m"] > 0,
                    "reference displacement and rotation disagree")
        if params is None:
            counts, _, se_counts, _ = linear(turns, ticks, origin=True)
            sign = 1 if counts > 0 else -1
            meters, _, se_meters, _ = linear(ticks, distance, origin=True)
            require(sign * meters > 0, f"{socket}: inconsistent sign")
            candidate[socket] = {
                "wheel": wheels.pop(), "sign": sign,
                "counts_per_turn": abs(counts), "m_per_count": abs(meters),
                "se_counts_per_turn": se_counts, "se_m_per_count": se_meters
            }
        p = (candidate if params is None else params)[socket]
        require(p["wheel"] == group[0]["wheel"],
                f"{socket}: holdout wheel changed")
        for r, t in zip(group, ticks):
            count = p["sign"] * t
            # Test observed scale against both fit and decoded nominal.
            observed = count / r["turns"]
            error = observed - p["counts_per_turn"]
            nominal = max(nominal, abs(observed - NOMINAL_COUNTS))
            errors.append({
                "t_us": r["t_us"], "start_us": r["start_us"], "socket": socket,
                "observed_turns": r["turns"],
                "counts_per_turn_error": error,
                "distance_error_m": count * p["m_per_count"] - r["distance_m"]
            })
            require(count * r["turns"] > 0, f"{socket}: sign disagreement")
    model = candidate if params is None else params
    require(len({p["wheel"] for p in model.values()}) == 4,
            "wheel mapping is not one-to-one")
    return model, errors, {"counts_per_turn_error": nominal}, {}


def affine(kind, rows, params):
    xkey, ykey, metric = {
        "voltage": ("pin_mv", "reference_v", "error_v"),
        "sonar": ("echo_us", "reference_mm", "error_mm")
    }[kind]
    x = [r[xkey] for r in rows]
    y = [r[ykey] for r in rows]
    require(min(len(set(x)), len(set(y))) >= 3,
            f"{kind}: need at least three different reference points")
    if params is None:
        gain, offset, se_gain, se_offset = linear(x, y)
        require(gain > 0, f"{kind}: nonpositive gain")
        params = {"gain": gain, "offset": offset, "input": xkey,
                  "output": ykey, "range": [min(x), max(x)],
                  "se_gain": se_gain, "se_offset": se_offset}
    else:
        low, high = params["range"]
        require(low <= min(x) and max(x) <= high,
                f"{kind}: extrapolation outside fit range")
    errors = [
        {"t_us": r["t_us"], metric: params["gain"] * r[xkey]
         + params["offset"] - r[ykey]} for r in rows
    ]
    return params, errors, {}, {"range": [min(x), max(x)]}


def axes(rows, key, statistic=statistics.fmean):
    return [statistic(a) for a in zip(*(r[key] for r in rows))]


def orientation(rows):
    """Signed permutation from ±gravity. Refuse ambiguous or mirrored axes."""
    means = {pose: axes([r for r in rows if r["pose"] == pose],
                        "accel_mps2") for pose in POSES}
    indices, signs = [], []
    for axis in AXES:
        diff = [x - y for x, y in zip(means["+" + axis], means["-" + axis])]
        rank = sorted(range(3), key=lambda i: abs(diff[i]), reverse=True)
        require(abs(diff[rank[0]]) > abs(diff[rank[1]]),
                "ambiguous orientation")
        indices.append(rank[0])
        signs.append(1 if diff[rank[0]] > 0 else -1)
    inversions = sum(a > b for i, a in enumerate(indices)
                     for b in indices[i + 1:])
    require(len(set(indices)) == 3 and
            (-1)**inversions * math.prod(signs) == 1,
            "orientation is not a right-handed permutation")
    return [("+" if s > 0 else "-") + AXES[i] for s, i in zip(signs, indices)]


def inertial(rows, params):
    windows = {}
    previous = None
    for r in rows:
        require(previous == r["window"] or r["window"] not in windows,
                "discontinuous static window")
        windows.setdefault(r["window"], []).append(r)
        previous = r["window"]
    require({r["pose"] for r in rows} == set(POSES),
            "six independent static pose labels required")
    if params is None:
        sigma = axes(rows, "gyro_radps", statistics.stdev)
        params = {"body_xyz_from_chip": orientation(rows),
                  "chip_bias_radps": axes(rows, "gyro_radps"),
                  "se_bias_radps": [s / math.sqrt(len(rows)) for s in sigma]}
    details = []
    for name, group in windows.items():
        require(len(group) >= 2 and len({r["pose"] for r in group}) == 1,
                f"{name}: need a repeated static pose")
        times = [r["t_us"] for r in group]
        longest = max(b - a for a, b in zip(times, times[1:]))
        span = (times[-1] - times[0]) / 1e6
        drift = [(b - a) / span for a, b in zip(
            group[0]["gyro_radps"], group[-1]["gyro_radps"])]
        details.append({
            "window": name, "pose": group[0]["pose"], "n": len(group),
            "start_us": times[0], "end_us": times[-1],
            "sampling_limit_hz": 500000 / longest,
            "chip_mean_radps": axes(group, "gyro_radps"),
            "chip_std_radps": axes(group, "gyro_radps", statistics.stdev),
            "chip_drift_radps2": drift,
        })
    noise = max(max(w["chip_std_radps"]) for w in details)
    drift = max(max(a) - min(a) for a in zip(
        *(w["chip_mean_radps"] for w in details)))
    errors = []
    for r in rows:
        target = [0.0] * 3
        direction = 1 if r["pose"][0] == "+" else -1
        target[AXES.index(r["pose"][1])] = direction * r["gravity_mps2"]
        body = [(1 if a[0] == "+" else -1) * r["accel_mps2"][AXES.index(a[1])]
                for a in params["body_xyz_from_chip"]]
        errors.append({
            "t_us": r["t_us"],
            "accel_error_mps2": math.dist(body, target),
            "gyro_error_radps": math.dist(
                r["gyro_radps"], params["chip_bias_radps"])
        })
    return params, errors, {"noise_radps": noise, "drift_radps": drift}, {
        "windows": details
    }


def evaluate(kind, capture, minimum, params=None):
    samples = capture["samples"]
    rows = [r for r in samples if r["status"] == "ok"]
    require(len(rows) >= minimum, "not enough valid samples")
    if kind == "encoder":
        result = encoders(rows, params)
    elif kind == "imu":
        result = inertial(rows, params)
    else:
        result = affine(kind, rows, params)
    model, errors, maxima, extra = result
    stats = {}
    for key in LIMITS[kind]:
        if key in errors[0]:
            values = [e[key] for e in errors]
            stats[key] = {
                "mean": statistics.fmean(values),
                "rmse": math.sqrt(statistics.fmean(v * v for v in values)),
                "sample_std": statistics.stdev(values)
            }
            maxima[key] = max(maxima.get(key, 0), max(map(abs, values)))
    maxima["invalid_fraction"] = (len(samples) - len(rows)) / len(samples)
    return model, {
        "samples": len(samples), "status": dict(Counter(
            s["status"] for s in samples)),
        "first_us": min(r.get("start_us", r["t_us"]) for r in samples),
        "last_us": samples[-1]["t_us"],
        "maxima": maxima, "residuals": errors, "statistics": stats, **extra
    }
