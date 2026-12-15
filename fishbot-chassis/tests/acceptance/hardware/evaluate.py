"""Offline H01-H11 evidence review. No device, release or control interface."""
import argparse
from contextlib import redirect_stdout
import csv
from datetime import datetime, timedelta, timezone
from decimal import Decimal, localcontext
import hashlib
import io
import json
from pathlib import Path, PureWindowsPath
import re
import sys

from jsonschema import Draft7Validator

from criteria import MATRIX, POWERED, STATIC, WHEELS

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from bench import check_t07, check_t08


SCHEMA = json.loads((HERE / "schema.json").read_bytes())
Draft7Validator.check_schema(SCHEMA)
VALIDATOR = Draft7Validator(SCHEMA)
DECIMAL = re.compile(SCHEMA["definitions"]["decimal"]["pattern"])
CSV_HEADER = ["case", "trial", "metric", "value", "unit"]
BENCH_HEADER = {
    "H07": ["target_mps", "trial", "t_s", "measured_mps", "resolution_mps"],
    "H09": ["mode", "trial", "external", "wheel"],
}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def decode(raw):
    def unique(pairs):
        result = dict(pairs)
        require(len(result) == len(pairs), "duplicate key")
        return result

    def reject(value):
        raise ValueError(f"expected integer or decimal string: {value}")

    data = json.loads(raw.decode("utf-8-sig"), object_pairs_hook=unique,
                      parse_constant=reject, parse_float=reject)
    error = next(VALIDATOR.iter_errors(data), None)
    if error:
        raise ValueError(f"{error.json_path}: {error.message}")
    return data


def digest(data):
    canonical = json.dumps(data, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(canonical.encode()).hexdigest()


def stamp(value):
    return datetime.strptime(value, "%Y-%m-%dT%H:%M:%SZ").replace(
        tzinfo=timezone.utc)


def known(value):
    return value.casefold() not in {
        "unknown", "n/a", "none", "null", "-", "tbd", "未知", "待定"}


def known_device(device):
    if not device or not all(known(s) for s in device.values()):
        return False
    identity = device["id"].casefold().removeprefix("0x")
    if not re.sub(r"[-:._ 0]", "", identity):
        return False
    return all(set(device[k]) != {"0"}
               for k in ("git", "image_sha256", "config_sha256"))


def derived_hashes(run):
    hashes = {file["sha256"] for file in run["bench"].values()}
    if run["measurements"]:
        hashes.add(run["measurements"]["sha256"])
    return hashes


def nonexternal_hashes(data):
    """A renamed copy of a known device or simulated record stays ineligible."""
    hashes = {s["file"]["sha256"] for s in data["serial"]}
    for item in data["items"].values():
        if not item or not item["run"]:
            continue
        run = item["run"]
        refs = item["plan"]["references"] if item["plan"] else {}
        if (run["source"] != "external"
                or any(r["source"] != "external" for r in refs.values())):
            hashes.update(derived_hashes(run))
        for role, entry in run["raw"].items():
            ref = refs.get(role)
            if (run["source"] != "external"
                    or (ref and ref["source"] != "external")):
                hashes.add(entry["sha256"])
    return hashes


def read_file(folder, entry, gaps, *, csv_data=False):
    """Verify the exact bytes parsed. Stream large scope archives."""
    name = entry["path"]
    path = Path(name)
    require(not PureWindowsPath(name).anchor and "\\" not in name
            and ":" not in name and ".." not in path.parts,
            f"require relative path: {name}")
    path = (folder / path).resolve()
    require(path.is_relative_to(folder), f"path outside manifest: {name}")
    if not path.is_file() or path.stat().st_size == 0:
        gaps.append(f"missing or empty file: {name}")
        return None
    sha = hashlib.sha256()
    buf = bytearray()
    with path.open("rb") as handle:
        while block := handle.read(1024 * 1024):
            sha.update(block)
            if csv_data:
                buf.extend(block)
    require(sha.hexdigest() == entry["sha256"], f"SHA-256 mismatch: {name}")
    return buf


def csv_rows(folder, entry, header, gaps):
    raw = read_file(folder, entry, gaps, csv_data=True)
    if raw is None:
        return []
    reader = csv.reader(io.StringIO(raw.decode("utf-8-sig"), newline=""),
                        strict=True)
    require(next(reader, []) == header, f"CSV header: {entry['path']}")
    rows = []
    for row in reader:
        require(len(row) == len(header) and all(row),
                f"invalid CSV row {reader.line_num}")
        rows.append(dict(zip(header, row)))
    return rows


def number(value, signed=False):
    text = value.removeprefix("-") if signed else value
    require(DECIMAL.fullmatch(text), f"invalid decimal: {value}")
    return Decimal(value)


def plan_checks(key, plan, device, folder, report):
    gaps = report["gaps"]
    stamp(plan["frozen_at"])
    for field in ("operator", "reviewer", "conditions", "load", "sync",
                  "coverage", "stop"):
        if not known(plan[field]):
            gaps.append(f"unknown plan.{field}")
    if plan["operator"].casefold() == plan["reviewer"].casefold():
        gaps.append("self review")
    if not plan["source"] or not known(plan["source"]["version"]):
        gaps.append("missing versioned threshold source")
    else:
        read_file(folder, plan["source"]["file"], gaps)
    refs = plan["references"]
    require(refs.keys() <= set(report["references"]), "unknown reference")
    for role in report["references"]:
        ref = refs.get(role)
        if not ref:
            gaps.append(f"missing instrument: {role}")
            continue
        name = ref["instrument"].casefold()
        if (ref["source"] != "external" or not known(name)
                or (device and name == device["id"].casefold())):
            gaps.append(f"no independent instrument: {role}")
        require(stamp(ref["valid_from"]) < stamp(ref["valid_until"]),
                f"invalid calibration interval: {role}")
    limits = plan["limits"]
    require(limits.keys() <= report["criteria"].keys(), "unknown metric")
    for name, rule in report["criteria"].items():
        limit = limits.get(name)
        if not limit or limit["value"] is None:
            gaps.append(f"threshold pending: {name}")
            continue
        require(limit["unit"] == rule["unit"], f"threshold unit: {name}")
        if rule["op"] == "true":
            require(number(limit["value"]) == 1
                    and number(limit["uncertainty"]) == 0,
                    f"boolean criterion cannot change: {name}")
    if key in BENCH_HEADER:
        require(plan["trials"] == 3, "T07/T08 require exactly three trials")
    require(key == "H07" or "t07" not in plan, "unexpected T07 limits")
    require(key == "H09" or "t08" not in plan, "unexpected T08 limits")
    if key == "H09" and "t08" not in plan:
        gaps.append("missing T08 reference uncertainty")
    if key == "H07":
        t07 = plan.get("t07")
        if t07 is None:
            gaps.append("missing T07 targets or resolution bound")
        else:
            targets = {number(t, True) for t in t07["targets_mps"]}
            require(len(targets) == len(t07["targets_mps"])
                    and 0 not in targets and min(targets) < 0 < max(targets)
                    and number(t07["resolution_mps"]) > 0,
                    "T07 requires distinct signed targets and resolution")
    motion = plan["motion"]
    require(not motion or key not in STATIC, "static review with motion")
    if key in POWERED and not motion:
        gaps.append("missing bounded motion plan")
    if motion and not all(known(motion[k]) for k in
                          ("path", "envelope", "link_loss")):
        gaps.append("incomplete motion plan")
    report["plan_sha256"] = digest(dict(item=key, device=device, plan=plan))


def measurements(folder, run, plan, report):
    gaps = report["gaps"]
    if not run["measurements"]:
        gaps.append("missing measurements")
        return
    rows = csv_rows(folder, run["measurements"], CSV_HEADER, gaps)
    seen = set()
    results = report["results"]
    for row in rows:
        case, metric = row["case"], row["metric"]
        trial = int(row["trial"])
        sample = (case, trial, metric)
        require(case in report["cases"] and metric in report["criteria"]
                and 1 <= trial <= plan["trials"] and str(trial) == row["trial"]
                and sample not in seen, f"invalid or duplicate row: {sample}")
        seen.add(sample)
        rule = report["criteria"][metric]
        unit = rule["unit"]
        require(row["unit"] == unit, f"unit mismatch: {sample}")
        value = number(row["value"])
        if unit in ("bool", "count", "B"):
            require(value == int(value), f"non-integral reading: {sample}")
        if unit == "bool":
            require(value in (0, 1), f"invalid boolean: {sample}")
        limit = plan["limits"].get(metric)
        if not limit or limit["value"] is None:
            results.append(dict(**row, limit=limit, within_limit=None))
            continue
        threshold = number(limit["value"])
        uncertainty = number(limit["uncertainty"])
        if rule["op"] == "true":
            ok = value == 1
        elif rule["op"] == "le":
            ok = value + uncertainty <= threshold
        else:
            ok = value - uncertainty >= threshold
        results.append(dict(**row, limit=limit, within_limit=ok))
        if not ok:
            report["failures"].append(f"{case}/{trial}/{metric}")
    expected = len(report["cases"]) * len(report["criteria"]) * plan["trials"]
    if len(seen) != expected:
        gaps.append(f"incomplete measurement coverage: {len(seen)}/{expected}")


def bench_cases(key, plan, rows):
    """Also check each original T07/T08 rule at the uncertainty edges."""
    yield "measured", rows
    if key == "H07" and "t07" in plan:
        bound = number(plan["t07"]["speed_uncertainty_mps"])
        if bound:
            worst = []
            for row in rows:
                x = Decimal(row["measured_mps"])
                target = Decimal(row["target_mps"])
                edge = x + bound if x >= target else x - bound
                worst.append(dict(row, measured_mps=str(edge)))
            yield "speed bound", worst
    if key == "H09" and "t08" in plan:
        distance = number(plan["t08"]["distance_uncertainty_m"])
        yaw = number(plan["t08"]["yaw_uncertainty_deg"])
        if distance or yaw:
            for sign in (-1, 1):
                shifted = []
                for row in rows:
                    bound = yaw if row["mode"] == "turn" else distance
                    edge = Decimal(row["external"]) + sign * bound
                    shifted.append(dict(row, external=str(edge)))
                yield f"reference bound {sign:+}", shifted


def benchmark(key, plan, run, folder, report, elapsed):
    entries, gaps = run["bench"], report["gaps"]
    required = WHEELS if key == "H07" else ("T08",) if key == "H09" else ()
    require(entries.keys() <= set(required), "unexpected bench file")
    hashes = set()
    trial_end = {}
    for name in required:
        entry = entries.get(name)
        if not entry:
            gaps.append(f"missing {key} CSV: {name}")
            continue
        if entry["sha256"] in hashes:
            gaps.append(f"reused wheel record: {name}")
        hashes.add(entry["sha256"])
        rows = csv_rows(folder, entry, BENCH_HEADER[key], gaps)
        for row in rows:
            for field, value in row.items():
                if field != "mode":
                    number(value, signed=True)
            if key == "H07":
                trial = name, Decimal(row["target_mps"]), row["trial"]
                trial_end[trial] = max(trial_end.get(trial, Decimal(0)),
                                       Decimal(row["t_s"]))
        if key == "H07" and plan.get("t07"):
            t07 = plan["t07"]
            if ({Decimal(r["target_mps"]) for r in rows}
                    != {Decimal(v) for v in t07["targets_mps"]}):
                gaps.append(f"target set differs from plan: {name}")
            if any(Decimal(r["resolution_mps"]) > Decimal(t07["resolution_mps"])
                   for r in rows):
                gaps.append(f"unsubstantiated resolution: {name}")
        output = io.StringIO()
        try:
            with redirect_stdout(output):
                check = check_t07 if key == "H07" else check_t08
                for label, samples in bench_cases(key, plan, rows):
                    print(label)
                    if not check(samples):
                        report["failures"].append(f"bench: {name} {label}")
        except ValueError as exc:
            gaps.append(f"{name}: {exc}")
        report["bench"][name] = output.getvalue().splitlines()
    if key == "H07":
        # Single-wheel trials are sequential. Even samples outside the
        # steady-state scoring window occupy part of their trial.
        minimum = sum(trial_end.values(), Decimal(0))
        report["min_trial_time_s"] = str(minimum)
        if minimum > int(elapsed.total_seconds()):
            gaps.append("T07 trials exceed the measurement window")
        if plan["motion"] and minimum * 1000 > plan["motion"]["timeout_ms"]:
            gaps.append("T07 trials exceed the frozen motion timeout")


def check_run(key, item, device, folder, report, previous, nonexternal):
    plan, run, review = item["plan"], item["run"], item["review"]
    gaps = report["gaps"]
    report["run_sha256"] = digest(run)
    report["capture_id"] = run["capture_id"]
    report["evidence"] = run
    require(run["plan_sha256"] == report["plan_sha256"], "plan digest changed")
    if run["device"] != device:
        gaps.append("different device, hardware, firmware or configuration")
    if run["source"] != "external":
        gaps.append("no external measurements")
    if run["aborted"] or run["deviations"]:
        gaps.append("aborted or deviated from plan")
    start, end = stamp(run["started_at"]), stamp(run["ended_at"])
    require(start < end, "invalid measurement window")
    if stamp(plan["frozen_at"]) >= start:
        gaps.append("thresholds not frozen before run")
    if end > datetime.now(timezone.utc):
        gaps.append("measurement in the future")
    if plan["motion"]:
        timeout = timedelta(milliseconds=plan["motion"]["timeout_ms"])
        if end - start > timeout:
            gaps.append("motion plan time limit exceeded")
    if key in POWERED or plan["motion"]:
        for pre in STATIC:
            result = previous[pre]
            if (result["status"] != "MEETS_CRITERIA"
                    or stamp(result["review"]["reviewed_at"]) >= start):
                gaps.append(f"missing prior independent review: {pre}")
    require(run["raw"].keys() <= set(report["references"]), "unknown raw role")
    derived = derived_hashes(run)
    if derived & nonexternal:
        gaps.append("non-external measurement or benchmark table")
    if plan["source"]:
        source = plan["source"]["file"]["sha256"]
        if source in derived or source in nonexternal:
            gaps.append("threshold source not independent of measurements")
        derived.add(source)
    for role in report["references"]:
        ref = plan["references"].get(role)
        if ref and (start < stamp(ref["valid_from"])
                    or end >= stamp(ref["valid_until"])):
            gaps.append(f"instrument outside calibration interval: {role}")
        raw = run["raw"].get(role)
        if not raw:
            gaps.append(f"missing raw reference: {role}")
        else:
            read_file(folder, raw, gaps)
            if raw["sha256"] in derived or raw["sha256"] in nonexternal:
                gaps.append(f"non-independent raw reference: {role}")
    measurements(folder, run, plan, report)
    benchmark(key, plan, run, folder, report, end - start)
    failed = report["failures"] and not gaps
    if review is None:
        gaps.append("missing independent review")
    else:
        require(report["run_sha256"] == review["run_sha256"],
                "run digest changed")
        reviewed = stamp(review["reviewed_at"])
        if (review["by"] != plan["reviewer"] or reviewed < end
                or reviewed > datetime.now(timezone.utc)
                or review["decision"] != "accepted"):
            gaps.append("missing applicable independent acceptance")
    # An adverse measurement remains a failure when a reviewer rejects it.
    if failed:
        return "FAIL"
    return "INSUFFICIENT" if gaps else "MEETS_CRITERIA"


def evaluate(path):
    folder = path.resolve().parent
    raw = path.read_bytes()
    data = decode(raw)
    device = data["device"]
    summary = dict(schema_version=1, qualification="NOT_ISSUED", device=device,
                   manifest_sha256=hashlib.sha256(raw).hexdigest(),
                   serial=data["serial"], items={}, gaps=[])
    if not known_device(device):
        summary["gaps"].append("unknown device or build")
    serial = data["serial"]
    require(len({s["capture_id"] for s in serial}) == len(serial),
            "duplicate serial capture id")
    nonexternal = nonexternal_hashes(data)
    for entry in serial:
        read_file(folder, entry["file"], summary["gaps"])
    for key, spec in MATRIX.items():
        item = data["items"][key]
        observed = [s["capture_id"] for s in serial if key in s["items"]]
        report = dict(**spec, serial=observed, results=[], failures=[],
                      bench={}, gaps=list(summary["gaps"]))
        plan = item and item["plan"]
        report["plan"] = plan
        if key in POWERED or (plan and plan["motion"]):
            report["prior_reviews"] = list(STATIC)
        if key in BENCH_HEADER:
            report["required_bench"] = list(WHEELS) if key == "H07" else ["T08"]
        summary["items"][key] = report
        gaps = report["gaps"]
        attempted = observed or (item and item["run"])
        report["status"] = "INSUFFICIENT" if attempted else "NOT_RUN"
        try:
            if item:
                require(not item["review"] or item["run"],
                        "review without run")
            if not plan:
                gaps.append("missing frozen test plan and thresholds")
            else:
                report["review"] = item["review"]
                plan_checks(key, plan, device, folder, report)
            if not item or not item["run"]:
                gaps.append("missing external measurements")
            elif item["plan"]:
                with localcontext() as ctx:
                    ctx.prec = 80
                    report["status"] = check_run(
                        key, item, device, folder, report, summary["items"],
                        nonexternal)
        except (ValueError, csv.Error, OSError, ArithmeticError) as exc:
            report["status"] = "INVALID"
            gaps.append(str(exc))
    statuses = {r["status"] for r in summary["items"].values()}
    if "INVALID" in statuses:
        summary["status"] = "INVALID"
    elif "FAIL" in statuses:
        summary["status"] = "FAIL"
    elif statuses == {"MEETS_CRITERIA"}:
        summary["status"] = "EVIDENCE_COMPLETE"
    elif statuses == {"NOT_RUN"}:
        summary["status"] = "NOT_RUN"
    else:
        summary["status"] = "INSUFFICIENT"
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--out", type=Path, help="new JSON report file")
    args = parser.parse_args()
    try:
        report = evaluate(args.manifest)
    except (OSError, ValueError, RecursionError) as exc:
        report = dict(status="INVALID", qualification="NOT_ISSUED",
                      gaps=[str(exc)])
    raw = (json.dumps(report, ensure_ascii=False, indent=2) + "\n").encode()
    if args.out:
        try:
            with args.out.open("xb") as output:
                output.write(raw)
        except OSError as exc:
            parser.error(str(exc))
    else:
        sys.stdout.buffer.write(raw)
    return {"INVALID": 2, "EVIDENCE_COMPLETE": 0}.get(report["status"], 1)


if __name__ == "__main__":
    raise SystemExit(main())
