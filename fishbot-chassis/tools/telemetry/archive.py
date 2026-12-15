"""Deterministic archive files. The manifest is replaced only after flush."""
import hashlib
import json
import os
from pathlib import Path
import re

from . import SCHEMA

REQUIRED = {
    "raw.bin", "arrival.jsonl", "records.jsonl", "quality.json",
    "issues.jsonl", "frames.csv", "metrics.json", "report.html",
    "battery.csv", "encoder.csv", "faults.csv", "health.csv",
    "imu.csv", "sonar.csv", "timing.csv",
}


def line(obj):
    return (json.dumps(obj, sort_keys=True, allow_nan=False,
                       separators=(",", ":")) + "\n").encode("ascii")


def write_json(path, obj):
    temp = path.with_suffix(".part")
    with temp.open("wb") as f:
        f.write(line(obj))
        f.flush()
        os.fsync(f.fileno())
    temp.replace(path)


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as f:
        while block := f.read(65536):
            sha.update(block)
        return {"sha256": sha.hexdigest(), "size": f.tell()}


def finish(out, manifest):
    files = {path.name: digest(path) for path in sorted(out.iterdir())
             if path.is_file() and path.name != "manifest.json"}
    if missing := REQUIRED.difference(files):
        raise ValueError(f"missing archive output: {sorted(missing)}")
    manifest["files"] = files
    manifest["complete"] = not manifest["reasons"]
    write_json(out / "manifest.json", manifest)


def _unique(items):
    obj = dict(items)
    if len(items) != len(obj):
        raise ValueError("duplicate JSON key")
    return obj


def verify(path: Path) -> dict:
    """Check required members and all declared SHA-256 digests.

    This is a content consistency check. Callers must also inspect complete,
    source, capture_id and the identity of each relevant segment.
    """
    data = json.loads((path / "manifest.json").read_bytes(),
                      object_pairs_hook=_unique)
    if (not isinstance(data, dict) or type(data.get("schema")) is not int
            or data["schema"] != SCHEMA
            or not isinstance(data.get("complete"), bool)
            or not isinstance(data.get("capture_id"), str)
            or data.get("source") not in ("serial", "file", "stdin")
            or not isinstance(data.get("segments"), list)
            or not isinstance(data.get("reasons"), list)
            or data["complete"] != (not data["reasons"])
            or not isinstance(data.get("files"), dict)
            or not REQUIRED.issubset(data["files"])):
        raise ValueError("invalid or unfinished capture manifest")
    for name, expected in data["files"].items():
        item = path / name
        if (not re.fullmatch(r"[a-z][a-z0-9_.-]*", name)
                or not item.is_file() or item.is_symlink()
                or not isinstance(expected, dict)
                or type(expected.get("size")) is not int
                or digest(item) != expected):
            raise ValueError(f"archive member mismatch: {name}")
    return data
