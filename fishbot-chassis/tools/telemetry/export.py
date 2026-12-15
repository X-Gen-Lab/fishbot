"""Stream decoded records, integrity issues and a frame-to-byte index."""
from collections import Counter
import csv

from .archive import line, write_json

INDEX = ("segment offset length kind version boot_id frame_seq tx_us "
         "cycle event_seq frame_gap code quality report_offset "
         "report_length").split()
FRAMES = ("identity", "sample", "health", "event")
CUMULATIVE = ("events_dropped", "samples_dropped", "missed")


def _segment(row):
    return dict(segment=row["segment"], offset=row["offset"], identity=None,
                kinds=Counter(), frame_gaps=0, valid_frames=0,
                bad_frames=0, device_counters={})


def _update(segment, row):
    kind = row["kind"]
    segment["kinds"][kind] += 1
    segment["end_offset"] = row["offset"] + row["length"]
    if kind in FRAMES or kind == "legacy_report":
        segment["valid_frames"] += 1
    if kind == "error":
        segment["bad_frames"] += 1
    if kind in ("identity", "legacy_identity"):
        prior = segment["identity"]
        if not prior or (kind == "identity" and prior["kind"] != kind):
            segment["identity"] = row
    if kind == "health":
        segment["device_counters"] = {key: row[key] for key in CUMULATIVE}
    segment["frame_gaps"] += row.get("frame_gap", 0)
    if kind in FRAMES:
        segment.setdefault("first_tx_us", row["tx_us"])
        segment["last_tx_us"] = row["tx_us"]


def _reasons(segments, manifest):
    reasons = set(manifest["source_errors"])
    expected = manifest["device_id"]
    if not any(s["valid_frames"] for s in segments):
        reasons.add("no_valid_frames")
    if not any(s["identity"] for s in segments):
        reasons.add("missing_identity")
    for s in segments:
        if s["kinds"]["legacy_v4"]:
            reasons.add("legacy_shape_only")
        if s["frame_gaps"]:
            reasons.add("frame_gap")
        if s["bad_frames"]:
            reasons.add("decode_error")
        if not s["valid_frames"] and not s["identity"]:
            continue
        identity = s["identity"]
        if not identity or (identity["kind"] != "identity"
                            and any(s["kinds"][k] for k in FRAMES)):
            reasons.add("missing_identity")
            continue
        if identity["kind"] == "identity" and not any(
                s["kinds"][kind] for kind in ("sample", "health", "event")):
            reasons.add("no_observations")
        if identity["kind"] == "legacy_identity" and not s["valid_frames"]:
            reasons.add("no_observations")
        device_id = identity.get("device_id")
        if identity["kind"] == "identity" and not device_id:
            reasons.add("unknown_device")
        if expected and device_id != expected:
            reasons.add("device_mismatch")
        if manifest["source"] == "serial" and not expected:
            expected = device_id
    return sorted(reasons)


def normalize(out, records, manifest):
    """Quality is for the entire byte stream, independent of view filters."""
    by_segment = {}
    codes = Counter()
    with ((out / "records.jsonl").open("xb") as data,
          (out / "issues.jsonl").open("xb") as issues):
        for row in records:
            data.write(line(row))
            number = row["segment"]
            if number not in by_segment:
                by_segment[number] = _segment(row)
            segment = by_segment[number]
            if row["kind"] == "error" or row.get("quality"):
                issue = {k: row[k] for k in INDEX if k in row}
                issue["prior_tx_us"] = segment.get("last_tx_us")
                issues.write(line(issue))
                if row["kind"] == "error":
                    codes[row["code"]] += 1
                else:
                    codes.update(row["quality"])
            _update(segment, row)
    segments = list(by_segment.values())
    manifest["segments"] = segments
    manifest["quality_codes"] = codes
    reasons = _reasons(segments, manifest)
    manifest["reasons"] = reasons
    valid = sum(s["valid_frames"] for s in segments)
    bad = sum(s["bad_frames"] for s in segments)
    lost = sum(s["frame_gaps"] for s in segments)
    # A rejected frame can itself be the missing sequence. Never count a
    # sequence gap and a decoder rejection as two damaged frames.
    ratio = valid / (valid + bad) if valid + bad else None
    quality = dict(valid_frames=valid, bad_frames=bad, frame_gaps=lost,
                   valid_ratio=ratio, issues="issues.jsonl", codes=codes,
                   reasons=reasons, segments=segments)
    write_json(out / "quality.json", quality)


def frame_index(out, records):
    with (out / "frames.csv").open("w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f, INDEX, extrasaction="ignore",
                                lineterminator="\n")
        writer.writeheader()
        for row in records:
            writer.writerow(dict(row, quality="|".join(row["quality"])))
