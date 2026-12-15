"""Recompute a WP05 evidence chain without loading product configuration."""

import hashlib
import json
import math
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path

from models import LIMITS, UNITS, EvidenceGap, evaluate, require


FIELDS = {
    "encoder": ("socket wheel start_us ref_start_us start_count end_count "
                "turns distance_m"),
    "imu": "window pose gravity_mps2 accel_mps2 gyro_radps",
    "voltage": "pin_mv reference_v",
    "sonar": "echo_us reference_mm",
}
PARTS = ("fit", "holdout")
TIME = "%Y-%m-%dT%H:%M:%SZ"


def decode(raw):
    def unique(items):
        if len(items) != len(dict(items)):
            raise ValueError("duplicate JSON key")
        return dict(items)

    def number(value):
        result = float(value)
        if not math.isfinite(result):
            raise ValueError("nonfinite number")
        return result

    return json.loads(raw, object_pairs_hook=unique, parse_constant=number,
                      parse_float=number)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def digest(value):
    canonical = json.dumps(value, sort_keys=True, separators=(",", ":"),
                           allow_nan=False)
    return sha(canonical.encode())


def validate_schema(value, name):
    from jsonschema import Draft7Validator

    path = Path(__file__).with_name("evidence.v1.schema.json")
    defs = decode(path.read_bytes())["definitions"]
    validator = Draft7Validator({"definitions": defs,
                                 "$ref": "#/definitions/" + name})
    error = next(validator.iter_errors(value), None)
    if error:
        raise ValueError(f"{name} {error.json_path}: {error.message}")


def utc(value):
    return datetime.strptime(value, TIME).replace(tzinfo=timezone.utc)


def known(value):
    return value and value.strip().casefold() not in {
        "", "unknown", "n/a", "none", "null", "tbd", "未知", "待定"
    }


def check_plan(plan):
    scope = plan["scope"]
    kind = scope["kind"]
    require(all(known(v) and v.strip("0") for v in scope.values()),
            "unknown scope or device")
    require(known(plan["operator"]) and known(plan["limit_source"]),
            "operator or threshold source is missing")
    require(set(plan["limits"]) == {*LIMITS[kind], "invalid_fraction"},
            "incomplete or wrong threshold units")
    if plan["limits"]["invalid_fraction"] > 1:
        raise ValueError("invalid_fraction must be in [0, 1]")
    if kind == "encoder" and plan["limits"]["counts_per_turn_error"] >= 1980:
        raise ValueError("count error would permit a missing revolution")
    require(plan["fit"] != plan["holdout"], "shared fit/holdout ID")
    for part in PARTS:
        if not re.fullmatch("[a-z0-9-]+", plan[part]):
            raise ValueError("invalid capture ID")


def check_samples(capture, plan):
    kind = plan["scope"]["kind"]
    samples = capture["samples"]
    clock = capture["clock"]
    require(samples and clock and known(clock["method"]),
            "samples or clock alignment missing")
    common = {"t_us", "ref_us", "status"}
    fields = set(FIELDS[kind].split())
    previous = external = worst = 0
    endpoints = {}
    for row in samples:
        times = [(row["t_us"], row["ref_us"])]
        if row["status"] == "ok":
            if set(row) != common | fields:
                raise ValueError(f"wrong {kind} fields or units")
            if kind == "encoder":
                start = (row["start_us"], row["ref_start_us"])
                prior = endpoints.get(row["socket"], (0, 0))
                require(all(a <= b < c for a, b, c in zip(
                    prior, start, times[0])),
                        "reused or reversed encoder window")
                endpoints[row["socket"]] = times[0]
                times.append(start)
        elif set(row) != common or (
                row["status"] in ("no_echo", "multiple", "out_of_range")
                and kind != "sonar"):
            raise ValueError("unexpected values on an invalid sample")
        t, ref = times[0]
        simultaneous = (kind == "encoder" and row["status"] == "ok"
                        and t == previous and ref == external)
        require(simultaneous or (t > previous and ref > external),
                "duplicate or reversed device/reference timestamp")
        previous, external = t, ref
        for device_time, ref_time in times:
            diff = device_time - ref_time - clock["offset_us"]
            worst = max(worst, abs(diff) + clock["uncertainty_us"])
    require(worst <= plan["max_sync_us"], "synchronization outside limit")
    return worst


def check_reference(capture):
    instrument = capture["instrument"]
    scope = capture["scope"]
    require(instrument and known(instrument["id"]), "no independent reference")
    require(instrument["id"].strip().casefold()
            != scope["device"].strip().casefold(), "same-device truth")
    source = "external" if scope["source"] == "device" else "synthetic"
    require(instrument["source"] == source, "wrong reference source")
    uncertainty = instrument["uncertainty"]
    require(set(uncertainty) == set(UNITS[scope["kind"]]),
            "missing reference uncertainty or units")
    if source == "external":
        require(all(uncertainty.values()), "unknown external uncertainty")


def upper_bounds(kind, result, capture):
    """Guard residuals using the stated absolute reference error bounds."""
    bounds = result["maxima"].copy()
    uncertainty = capture["instrument"]["uncertainty"]
    for metric, unit in zip(LIMITS[kind], UNITS[kind]):
        if unit == "turns":
            # |ticks / turns| changes most at the smaller denominator.
            u = uncertainty[unit]
            sensitivity = []
            for row in result["residuals"]:
                angle = abs(row["observed_turns"])
                require(angle > u, "rotation not resolved by reference")
                delta = row["counts_per_turn_error"]
                scale = result["parameters"][row["socket"]]["counts_per_turn"]
                sensitivity.append(abs(scale + delta) * u / (angle - u))
            bounds[metric] += max(sensitivity)
        else:
            bounds[metric] += uncertainty[unit]
    return bounds


def read_batch(folder, revision, part, seen, after, expires, now):
    plan = revision["plan"]
    capture_id = plan[part]
    require(capture_id not in seen, f"reused capture ID {capture_id}")
    path = folder / ("capture-" + capture_id + ".json")
    require(path.is_file(), f"missing {path.name}")
    raw = path.read_bytes()
    require(sha(raw) == revision[part + "_sha256"],
            f"{path.name} SHA-256 mismatch, observed {sha(raw)}")
    capture = decode(raw)
    validate_schema(capture, "capture")
    require(capture["scope"] == plan["scope"]
            and capture["capture_id"] == capture_id
            and capture["operator"] == plan["operator"]
            and capture["plan_sha256"] == digest(plan),
            f"{capture_id}: scope, operator, ID or frozen plan mismatch")
    samples = capture["samples"]
    fingerprint = digest(samples)
    require(fingerprint not in seen, "reused sample batch")
    seen.update((capture_id, fingerprint))
    worst = check_samples(capture, plan)
    check_reference(capture)
    if plan["scope"]["source"] == "device":
        from telemetry_source import verify_device

        verify_device(folder, capture_id, capture, seen, utc(plan["frozen_at"]))
    elif capture.get("telemetry") is not None:
        raise ValueError("synthetic material cannot bind a serial archive")
    start = utc(capture["captured_at"])
    first = min(r.get("start_us", r["t_us"]) for r in samples)
    end = start + timedelta(microseconds=samples[-1]["t_us"] - first)
    instrument = capture["instrument"]
    expiry = utc(instrument["valid_until"])
    require(after < start and end <= now and end < expires,
            "overlapping, pre-freeze, future or out-of-scope capture")
    require(utc(instrument["calibrated_at"]) <= start and end < expiry,
            "instrument calibration did not cover the entire capture")
    return capture, worst, end, min(expiry, expires)


def recompute(folder, revision, seen, now):
    plan = revision["plan"]
    check_plan(plan)
    kind = plan["scope"]["kind"]
    last = utc(plan["frozen_at"])
    expires = utc(plan["valid_until"])
    require(last < expires, "invalid validity window")
    params = None
    report = {}
    failures = []
    for part in PARTS:
        batch, worst, last, expires = read_batch(
            folder, revision, part, seen, last, expires, now)
        params, result = evaluate(kind, batch, plan["min_valid"], params)
        result.update({
            "capture_id": plan[part], "sha256": revision[part + "_sha256"],
            "captured_at": batch["captured_at"], "max_sync_us": worst,
            "instrument": batch["instrument"], "parameters": params
        })
        result["upper_bounds"] = upper_bounds(kind, result, batch)
        for metric, bound in result["upper_bounds"].items():
            if bound > plan["limits"][metric]:
                failures.append(f"{part}.{metric}")
        report[part] = result
    return {"plan": plan, **report, "failures": failures}, last, expires


def review_status(revision, candidate, last, expires):
    review, revoked = revision["review"], revision["revocation"]
    status = "metrics_failed" if candidate["failures"] else "reviewable"
    if review:
        who = review["reviewer"].strip().casefold()
        operator = candidate["plan"]["operator"].strip().casefold()
        require(known(who) and who != operator, "missing or self review")
        require(review["candidate_sha256"] == digest(candidate),
                "review candidate digest mismatch")
        require(last < utc(review["at"]) < expires,
                "review outside valid window")
        last = utc(review["at"])
        if status != "metrics_failed":
            status = ("reviewed" if review["decision"] == "accept"
                      else "rejected")
    if revoked:
        require(review and revoked["review_sha256"] == digest(review),
                "revocation review digest mismatch")
        require(last < utc(revoked["at"]), "revocation predates review")
        status = "revoked"
        last = utc(revoked["at"])
    return status, last


def assess(folder, now, context=None, expected=None):
    """Validate every predecessor. Return only the newest candidate."""
    package = decode((folder / "package.json").read_bytes())
    validate_schema(package, "package")
    if context is not None:
        validate_schema(context, "scope")
    seen = set()
    previous = subject = last = None
    history = []
    for revision in package["revisions"]:
        plan = revision["plan"]
        scope = plan["scope"]
        key = (scope["kind"], scope["source"], scope["device"])
        require(subject is None or subject == key, "mixed subjects")
        subject = key
        require(plan["previous_sha256"] == previous, "broken revision chain")
        require(last is None or last < utc(plan["frozen_at"]),
                "revision predates prior evidence")
        candidate, last, expires = recompute(folder, revision, seen, now)
        status, last = review_status(revision, candidate, last, expires)
        require(last <= now, "future review or revocation")
        if now >= expires and status != "revoked":
            status = "expired"
        previous = digest(revision)
        if history:
            history[-1]["superseded_by"] = previous
        history.append({"status": status, "revision_sha256": previous})
    require(expected is None or expected == previous, "unexpected archive tip")
    require(context is None or context == scope, "scope changed")
    return {
        "status": status, "history": history,
        "scope_checked": context is not None,
        "plan_sha256": digest(plan), "candidate_sha256": digest(candidate),
        "review_sha256": (digest(revision["review"])
                          if revision["review"] else None),
        "revision_sha256": previous, "valid_until": expires.strftime(TIME),
        "candidate": candidate
    }
