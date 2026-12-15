"""FB1 offline reduction. No device dependencies or command path."""
from bisect import bisect_left
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean, pstdev


UINT32_MAX = (1 << 32) - 1
STATUS = ("ok", "no_device", "bus_error", "no_echo", "out_of_range",
          "stale", "not_ready")
AGE_US = {"encoder": 150000, "imu": 50000, "sonar": 250000,
          "battery": 500000}
MOTORS = ("m1", "m2", "m3", "m4")
AXES = ("accel_raw", "gyro_raw", "accel_mps2", "gyro_radps")
CHANNELS = {
    "encoder": [m + suffix for m in MOTORS
                for suffix in ("_count", "_delta", "_mps")],
    "timing": ["wake_us", "span_us", "commit_us", "total_us",
               "interval_us", "jitter_us"],
    "imu": [axis + "_" + k for axis in AXES for k in "xyz"],
    "battery": ["adc_raw", "pin_mv", "unfiltered_v", "voltage_v",
                "residual_v"],
    "sonar": ["echo_us", "range_m", "residual_m"],
}
BASE = ("segment offset length frame_seq tx_us source_us source_seq age_us "
        "status gap quality").split()
CONTROL = ("cycle boot state reason failed_wheel write_mask fault_write_mask "
           "off_failed_mask write_failed_mask off_failed timing_failed "
           "disabled off_requested commissioned permitted").split()
TRACE = ("first_fault first_cycle first_wakes first_release first_start "
         "first_end first_prior first_done first_valid first_reason").split()
HEALTH = ("cycle missed worst_us observations p50_us p95_us p99_us "
          "overrun wake_us span_us compute_us commit_peak_us copy_us "
          "off_failures driver_off_failures timing_faults faults "
          "events_dropped samples_dropped queue_peak stack service_stack "
          "diag_stack heap_min largest cause cleanup watchdog").split()
ECHO = ["reference", "alignment", "uncertainty_us"]
FIELDS = {
    "encoder": ["raw_valid", "valid", "previous", "odom_valid"],
    "timing": ["release", "start", "end", "sample_us", "wakes",
               "commit_valid", "timing_failed"],
    "imu": ["imu_kind", "sensor_valid"],
    "battery": ["sensor_valid", "observed_adc_raw", "observed_pin_mv",
                *ECHO],
    "sonar": ["sensor_valid", "echo_reason", "observed_echo_us", *ECHO],
    "health": [*HEALTH, *TRACE],
    "faults": ["type", "event_seq", "at_us", "source", "phase", "mask",
               "error", "related_seq", "related_us", *CONTROL, *TRACE,
               "raw_counts", "first_counts", "accel_raw", "gyro_raw",
               "adc_raw", "adc_mv", "echo_us", "echo_reason"],
}
REF_HEADER = ("segment boot_id device_id source source_us reference "
              "alignment uncertainty_us").split()


def _references(path):
    """Require exact pre-alignment and never approximate a missing match."""
    refs = {}
    if path is None:
        return refs
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames != REF_HEADER:
            raise ValueError("bad reference CSV header")
        for row in reader:
            if None in row or not all(row.values()):
                raise ValueError("bad reference CSV row")
            key = (int(row["segment"]), int(row["boot_id"]), row["device_id"],
                   row["source"], int(row["source_us"]))
            ref, sync = float(row["reference"]), row["alignment"]
            uncertainty = int(row["uncertainty_us"])
            if (key in refs or key[0] < 0 or key[1] <= 0 or key[4] <= 0
                    or key[3] not in {"battery_v", "sonar_m"}
                    or uncertainty < 0 or not math.isfinite(ref)
                    or not 0 <= ref <= 1e6 or not sync[0].isalnum()
                    or not sync.isprintable() or len(sync) > 128):
                raise ValueError("invalid or duplicate reference")
            refs[key] = dict(reference=ref, alignment=sync,
                             uncertainty_us=uncertainty)
    if not refs:
        raise ValueError("empty reference CSV")
    return refs


def _nominal():
    """Same canonical input digest as tools/configure.py, no build imports."""
    root = Path(__file__).resolve().parents[2] / "config"
    config = {k: json.loads((root / f"{k}.json").read_bytes())
              for k in ("board", "chassis", "calibration")}
    encoded = json.dumps(config, sort_keys=True, separators=(",", ":"))
    return dict(config=hashlib.sha256(encoded.encode()).hexdigest(),
                scales=config["calibration"]["meters_per_count"],
                limit=config["chassis"]["control"]["max_feedback_mps"])


def _times(row):
    # Zero timestamps in error samples are absent. Keep their TX location.
    return row.get("source_us") or row.get("tx_us") or 0


def _quality(row, code):
    if code not in row["quality"].split("|"):
        row["quality"] = "|".join(filter(None, (row["quality"], code)))


def _missing(row, name, code):
    row[name] = None
    row.setdefault("_issues", {})[name] = code
    _quality(row, f"{name}:{code}")


def _column(row, name, value, valid):
    if not valid:
        _missing(row, name, "mask")
    elif value is None or not math.isfinite(value):
        _missing(row, name, "missing")
    else:
        row[name] = value


def _quantile(sorted_values, percent):
    """Inclusive nearest rank, separate from device histogram bounds."""
    if sorted_values:
        return sorted_values[(len(sorted_values) * percent - 1) // 100]
    return None


def _stats(rows, name):
    values, stamps, reasons = [], [], Counter()
    last = None
    elapsed = change = 0
    for row in rows:
        value = row.get(name)
        if value is None:
            reason = row.get("_issues", {}).get(name, row["_status"])
            reasons[reason] += 1
            last = None
            continue
        t = _times(row)
        if last is not None and not row["gap"] and t > last[0]:
            elapsed += t - last[0]
            change += value - last[1]
        values.append(value)
        stamps.append(t)
        last = t, value
    n = len(values)
    span = stamps[-1] - stamps[0] if n else 0
    values.sort()
    result = dict(
        valid=n, total=len(rows), missing=dict(reasons),
        valid_ratio=n / len(rows) if rows else None,
        start_us=_times(rows[0]) if rows else None,
        end_us=_times(rows[-1]) if rows else None,
        rate_hz=(n - 1) * 1e6 / span if span > 0 else None,
        min=values[0] if n else None, max=values[-1] if n else None,
        mean=fmean(values) if n else None,
        stddev=pstdev(values) if n else None,
        drift_per_s=change * 1e6 / elapsed if elapsed else None,
    )
    for p in (50, 95, 99):
        result[f"p{p}"] = _quantile(values, p)
    if name in ("unfiltered_v", "range_m", "residual_v", "residual_m"):
        result["outliers"] = []
        if n >= 4:
            q1, q3 = (_quantile(values, p) for p in (25, 75))
            margin = 1.5 * (q3 - q1)
            for row in rows:
                x = row.get(name)
                if x is not None and not q1 - margin <= x <= q3 + margin:
                    result["outliers"].append(row["offset"])
                    _quality(row, f"{name}:outlier")
    if "_raw_" in name:
        result["saturated"] = sum(x in (-32768, 32767) for x in values)
    return result


def _base(rec):
    return dict(segment=rec["segment"], offset=rec["offset"],
                length=rec["length"], frame_seq=rec.get("frame_seq"),
                tx_us=rec.get("tx_us"), gap=0,
                quality="|".join(rec.get("quality", ())))


def _pick(rec, keys):
    return {key: rec[key] for key in keys if key in rec}


def _delta(row, old, motor, scale, limit):
    """The raw socket delta retains raw sign. Speeds already use SI signs."""
    key = motor + "_count"
    diff = motor + "_delta"
    if row.get(key) is None:
        _missing(row, diff, "invalid_endpoint")
    elif old is None or old.get(key) is None:
        _missing(row, diff, "no_baseline")
    elif row["gap"] or row["source_us"] <= old["source_us"]:
        _missing(row, diff, "gap")
    else:
        d = (row[key] - old[key]) & UINT32_MAX
        if d == 1 << 31:
            _missing(row, diff, "half_modulus")
            return
        if d > 1 << 31:
            d -= 1 << 32
        dt = row["source_us"] - old["source_us"]
        if abs(d) * scale * 1e6 > limit * dt:
            _missing(row, diff, "jump")
            return
        if row[key] - old[key] != d:
            _quality(row, f"{motor}:wrap")
        row[diff] = d


def _control(row, rec, previous, nominal):
    """Keep raw socket counts independent of whole-group estimation."""
    row.update(_pick(rec, FIELDS["encoder"]))
    timing = {**row, **_pick(rec, FIELDS["timing"])}
    if row["_status"] != "ok":
        return timing
    for i, m in enumerate(MOTORS):
        _column(row, m + "_count", rec["raw_counts"][i],
                rec["raw_valid"] & (1 << i))
        _column(row, m + "_mps", rec["measured"][i],
                rec["raw_valid"] == rec["valid"] == 15 and rec["odom_valid"])
        _delta(row, previous, m, nominal["scales"][i], nominal["limit"])
    for key, start, end in (("wake_us", "release", "start"),
                            ("span_us", "start", "end"),
                            ("total_us", "release", "sample_us")):
        if rec[start] and rec[end] >= rec[start]:
            timing[key] = rec[end] - rec[start]
        else:
            _missing(timing, key, "clock")
    _column(timing, "commit_us", rec["commit_us"], rec["commit_valid"])
    if (previous and previous["_status"] == "ok" and not row["gap"]
            and row["source_us"] > previous["source_us"]):
        timing["interval_us"] = row["source_us"] - previous["source_us"]
        timing["jitter_us"] = timing["interval_us"] - 50000
    else:
        for key in ("interval_us", "jitter_us"):
            _missing(timing, key, "gap" if previous else "no_baseline")
    return timing


def _sensor(row, rec, source):
    mask = rec["sensor_valid"]
    row["sensor_valid"] = mask
    if source == "imu":
        row["imu_kind"] = rec["imu_kind"]
        if row["_status"] == "ok":
            for name, field in zip(AXES, ("accel_raw", "gyro_raw",
                                         "accel", "gyro")):
                for k, value in zip("xyz", rec[field]):
                    _column(row, name + "_" + k, value, mask & 1)
                    if name.endswith("_raw") and value in (-32768, 32767):
                        _quality(row, f"{name}_{k}:saturated")
        return
    if source == "battery":
        columns = (("adc_raw", "adc_raw", 2), ("pin_mv", "adc_mv", 4),
                   ("unfiltered_v", "unfiltered_v", 16),
                   ("voltage_v", "voltage_v", 16))
    else:
        row["echo_reason"] = rec["echo_reason"]
        columns = (("echo_us", "echo_us", 8), ("range_m", "range_m", 8))
    for key, field, bit in columns:
        if mask & bit and key in ("adc_raw", "pin_mv", "echo_us"):
            row["observed_" + key] = rec[field]
        if row["_status"] == "ok":
            _column(row, key, rec[field], mask & bit)


def _residuals(rows, identity, refs, code, value, residual):
    for row in rows:
        if row.get(value) is not None:
            k = (row["segment"], identity.get("boot_id"),
                 identity.get("device_id"), code, row["source_us"])
            if k in refs:
                row.update(refs.pop(k))
                row[residual] = row[value] - row["reference"]
            else:
                row.setdefault("_issues", {})[residual] = "no_reference"
        elif row["_status"] == "ok":
            row.setdefault("_issues", {})[residual] = "invalid_measurement"


def _health(rec):
    """Convert V1.0 field names only where the semantics match FB1."""
    if rec["kind"] == "legacy_report":
        rec = dict(rec, cycle=rec["n"], worst_us=rec["max_us"],
                   span_us=rec["sample_us"], commit_peak_us=rec["commit_us"],
                   driver_off_failures=rec["hw_api_failures"],
                   offset=rec.get("report_offset", rec["offset"]),
                   length=rec.get("report_length", rec["length"]),
                   tx_us=rec["device_log_ms"] * 1000)
    row = {**_base(rec), **_pick(rec, HEALTH + TRACE)}
    row.update(source_seq=rec["cycle"], source_us=rec["tx_us"])
    for field in ("p50_us", "p95_us", "p99_us"):
        if rec[field] == UINT32_MAX:
            _quality(row, field + ":overflow")
            row[field] = None
        elif not rec["observations"]:
            row[field] = None
    for field in ("stack", "service_stack"):
        if rec.get(field) == 0:
            _quality(row, field + ":unavailable_or_zero")
    return row


def _reading(rec, source):
    tx = rec["tx_us"]
    if source == "encoder":
        seq, stamp, t = rec["cycle"], rec["sample_us"], rec["end"]
        status = 0 if rec["fresh"] else 5
    else:
        seq, status = rec[source + "_seq"], rec[source + "_status"]
        t = stamp = rec[source + "_us"]
    age = tx - stamp if stamp and tx >= stamp else None
    if not status and (age is None or age >= AGE_US[source]):
        status = 5
    reason = STATUS[status] if 0 <= status < len(STATUS) else "unknown"
    if not status and not 0 < t <= stamp:
        reason = "clock"
    row = dict(_base(rec), source_seq=seq, source_us=t, age_us=age,
               status=status, _status=reason)
    if reason != "ok":
        _quality(row, reason)
    return row


def _dedup(row, previous, source, rec, gaps):
    """Preserve status changes even when the source sequence has stalled."""
    if not previous:
        return False
    seq, old = row["source_seq"], previous["source_seq"]
    advance = (seq - old) & UINT32_MAX
    elapsed = row["source_us"] - previous["source_us"]
    if not advance:
        if source == "encoder" and old == UINT32_MAX and elapsed > 0:
            _quality(row, "cycle_saturated")
        elif elapsed or row["status"] != previous["status"]:
            # A transition may report a failure against the previous stamp.
            if row["_status"] == "ok":
                row["_status"] = "sequence_reused"
            _quality(row, "status_change")
            row["gap"] = 1
        else:
            return True
    elif advance >= 1 << 31 or elapsed <= 0:
        if row["_status"] == "ok":
            row["_status"] = "source_clock"
        _quality(row, "source_clock")
        row["gap"] = 1
    else:
        gaps[source] += advance - 1
        # Encoder and IMU streams are intentionally decimated on the wire.
        if ((source in ("battery", "sonar") and advance > 1)
                or (source in ("encoder", "imu") and elapsed > 75000)
                or source == "imu" and rec["imu_kind"] != previous["imu_kind"]):
            row["gap"] = 1
            _quality(row, "source_gap")
    return False


def _event_gaps(rows):
    last, missing = None, []
    for row in rows:
        if row["type"] != "event":
            continue
        event = row["event_seq"]
        if last is not None and event > last + 1:
            missing.append([last + 1, event - 1])
            _quality(row, "event_gap")
        elif last is not None and event <= last:
            _quality(row, "event_order")
        last = event
    return missing


def _split_events(rows):
    """Delayed FIFO delivery can reveal a bad sample *between* two frames."""
    indices = {"encoder": [r["source_seq"] for r in rows["encoder"]]}
    done = [r["sample_us"] for r in rows["timing"]]
    observed = {}
    for source in ("imu", "sonar", "battery"):
        indices[source] = [r["tx_us"] for r in rows[source]]
        observed[source] = {
            (r["source_seq"], r["source_us"], r["status"])
            for r in rows[source] if r["status"]
        }
    for event in rows["faults"]:
        if event["type"] == "first":
            # The first fault survives FIFO overflow. Treat it independently
            # of the corresponding event, without counting a second failure.
            src = 3
            cycle, mask = event["first_cycle"], event.get("first_valid", 15)
        elif event["type"] == "event":
            src, cycle, mask = event["source"], event["cycle"], event["mask"]
        else:
            continue
        if src == 3 and mask != 15:
            cycles = indices["encoder"]
            i = (bisect_left(done, event["at_us"]) if cycle == UINT32_MAX
                 else bisect_left(cycles, cycle))
            if not 0 < i < len(cycles):
                continue
            row = rows["encoder"][i]
            for j, motor in enumerate(MOTORS):
                if not mask & (1 << j):
                    key = motor + "_delta"
                    if row.get(key) is not None:
                        _missing(row, key, "event_invalid")
                    _quality(row, f"{motor}:event_gap")
                    row["gap"] = 1
        elif 4 <= src <= 6 and event["status"] != 0:
            source = ("imu", "sonar", "battery")[src - 4]
            evidence = (event["source_seq"], event["source_us"],
                        event["status"])
            if evidence in observed[source]:
                # Already counted as an explicit failed measurement.
                continue
            i = bisect_left(indices[source], event["at_us"])
            if i < len(rows[source]):
                row = rows[source][i]
                row["gap"] = 1
                _quality(row, "event_gap")


class _Segment:
    """Sequence and validity state must never leak across boot boundaries."""

    def __init__(self, number, nominal):
        self.number = number
        self.nominal = nominal
        self.identity = {}
        self.rows = {k: [] for k in FIELDS}
        self.legacy = []
        self.gaps = set()
        self.skips = Counter()
        self.frame_gaps = self.errors = 0
        self.kinds = Counter()
        self.state = self.first = None

    def append(self, rec):
        kind = rec["kind"]
        context = rec.get("_context")
        if not context:
            self.kinds[kind] += 1
        inside = rec.get("_tx_inside", not (context or rec.get("_first_only")))
        if rec.get("frame_gap") and inside:
            self.frame_gaps += rec["frame_gap"]
            self.gaps.update(AGE_US)
            self.gaps.add("health")
        if kind == "error":
            self.errors += 1
            self.gaps.update(AGE_US)
            self.gaps.add("health")
        elif kind == "identity" or (
                kind == "legacy_identity" and not self.identity.get("boot_id")):
            self.identity = _pick(rec, ("device_id", "boot_id", "git",
                                       "config", "fw", "sdk", "board",
                                       "commissioned", "period_us"))
        elif kind == "legacy_report":
            self.health(rec, self.legacy)
        elif kind == "health":
            if not rec.get("_first_only"):
                self.health(rec, self.rows["health"])
            if rec["first_fault"] and not self.first:
                self.first = dict(_base(rec), **_pick(rec, TRACE),
                                  first_counts=rec["first_counts"],
                                  type="first", at_us=rec["first_done"])
                self.rows["faults"].append(self.first)
        elif kind == "event":
            row = _base(rec)
            row.update(_pick(rec, ["source_us", "source_seq", "status",
                                   *FIELDS["faults"]]))
            row["type"] = "event"
            row["_context"] = context
            if rec["source"] == 3:
                row["timing_failed"] = bool(rec["error"] & 1)
                row["off_failed"] = bool(rec["error"] & 2)
            self.rows["faults"].append(row)
        elif kind == "sample":
            self.sample(rec)

    def health(self, rec, series):
        row = _health(rec)
        if ("health" in self.gaps or
                series and row["tx_us"] - series[-1]["tx_us"] > 1500000):
            row["gap"] = 1
            _quality(row, "stream_gap")
            if rec["kind"] == "health" or not self.rows["health"]:
                self.gaps.discard("health")
        series.append(row)

    def sample(self, rec):
        state = _pick(rec, CONTROL[1:])
        if state != self.state:
            row = dict(_base(rec), **state, cycle=rec["cycle"],
                       at_us=rec["sample_us"], type="state")
            self.rows["faults"].append(row)
            self.state = state
        for source in AGE_US:
            row = _reading(rec, source)
            series = self.rows[source]
            old = series[-1] if series else None
            if _dedup(row, old, source, rec, self.skips):
                continue
            if source in self.gaps:
                self.gaps.remove(source)
                row["gap"] = 1
                _quality(row, "stream_gap")
            if source == "encoder":
                timing = _control(row, rec, old, self.nominal)
                self.rows["timing"].append(timing)
            else:
                _sensor(row, rec, source)
            series.append(row)

    def reduce(self, refs):
        rows = self.rows
        fb1 = any(self.kinds[k] for k in ("identity", "health", "event",
                                         "sample"))
        if not fb1:
            rows["health"] = self.legacy
        _split_events(rows)
        rows["faults"] = [r for r in rows["faults"] if not r.get("_context")]
        gaps = _event_gaps(rows["faults"])
        _residuals(rows["battery"], self.identity, refs, "battery_v",
                   "unfiltered_v", "residual_v")
        _residuals(rows["sonar"], self.identity, refs, "sonar_m",
                   "range_m", "residual_m")
        latest = rows["health"][-1] if rows["health"] else {}
        result = dict(segment=self.number, kinds=dict(self.kinds),
                      identity=self.identity, errors=self.errors,
                      format="FB1" if fb1 else "text",
                      frame_gaps=self.frame_gaps, event_gaps=gaps,
                      device=latest, first_fault=self.first)
        for source, keys in CHANNELS.items():
            series = rows[source]
            summary = {k: _stats(series, k) for k in keys}
            skipped = self.skips["encoder" if source == "timing" else source]
            total = skipped + len(series)
            summary["unobserved"] = skipped
            summary["unobserved_ratio"] = skipped / total if total else None
            summary["gaps"] = sum(row["gap"] for row in series)
            result[source] = summary
        sonar = result["sonar"]
        n = len(rows["sonar"])
        sonar["no_echo"] = sum(r["status"] == 3 and r["echo_reason"] in (2, 3)
                               for r in rows["sonar"])
        sonar["no_echo_ratio"] = sonar["no_echo"] / n if n else None
        sonar["reasons"] = dict(Counter(str(r["echo_reason"])
                                        for r in rows["sonar"]))
        return result


def _table(rows, source):
    fields = [*BASE, *FIELDS[source], *CHANNELS.get(source, [])]
    table = [fields]
    for row in rows[source]:
        table.append([row.get(k) for k in fields])
    return table


def _export(out, metrics, segments):
    data = []
    for source in FIELDS:
        with (out / (source + ".csv")).open(
                "w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow([*BASE, *FIELDS[source],
                             *CHANNELS.get(source, [])])
            for i, segment in enumerate(segments):
                if i == len(data):
                    data.append({})
                table = _table(segment.rows, source)
                writer.writerows(table[1:])
                data[i][source] = table
    # Preserve 64-bit boot identifiers exactly in a browser's Number model.
    summaries = []
    for m in metrics["segments"]:
        identity = m["identity"].copy()
        if "boot_id" in identity:
            identity["boot_id"] = str(identity["boot_id"])
        summaries.append(dict(m, identity=identity))
    path = out / "manifest.json"
    manifest = json.loads(path.read_bytes()) if path.is_file() else {}
    packed = dict(segments=data, summaries=summaries,
                  origin=manifest.get("origin", "unknown"),
                  nominal=metrics["nominal"])
    text = json.dumps(packed, allow_nan=False, separators=(",", ":"),
                      sort_keys=True).replace("<", r"\u003c")
    page = Path(__file__).with_name("report.html").read_text("utf-8")
    script = Path(__file__).with_name("report.js").read_text("utf-8")
    page = page.replace("__FISHBOT_SCRIPT__", script)
    html = page.replace("__FISHBOT_DATA__", text)
    (out / "report.html").write_bytes(html.encode("utf-8"))
    (out / "metrics.json").write_bytes(
        (json.dumps(metrics, allow_nan=False, sort_keys=True,
                    separators=(",", ":")) + "\n").encode("ascii"))


def analyze(records, out=None, references=None):
    """Reduce a verified decoder stream. Optional files are deterministic."""
    refs = _references(references)
    nominal = _nominal()
    groups = {}
    for rec in records:
        number = rec["segment"]
        if number not in groups:
            groups[number] = _Segment(number, nominal)
        groups[number].append(rec)
    segments = [g for g in groups.values() if g.kinds]
    metrics = dict(schema=1, nominal=nominal,
                   segments=[group.reduce(refs) for group in segments])
    if refs:
        raise ValueError("unmatched, stale or invalid reference sample")
    if out is not None:
        _export(Path(out), metrics, segments)
    return metrics


def source_rows(records, segment, source):
    """Recompute source rows for calibration, independently of exported CSV."""
    group = _Segment(segment, _nominal())
    for record in records:
        if record["segment"] == segment:
            group.append(record)
    group.reduce({})
    return group.rows[source]
