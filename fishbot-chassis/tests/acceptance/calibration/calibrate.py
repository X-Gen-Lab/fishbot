"""WP05 offline CLI. All commands write JSON to stdout only."""

import argparse
import json
from datetime import datetime, timezone
from pathlib import Path

from evidence import (
    FIELDS, LIMITS, UNITS, EvidenceGap, assess, decode, digest, sha, utc
)


def template(kind):
    """Empty intake forms, intentionally incomplete until filled."""
    scope = dict.fromkeys(("device", "hardware", "component", "source",
                           "condition", "git", "config_sha256"))
    scope["kind"] = kind
    plan = dict.fromkeys(("previous_sha256", "operator", "frozen_at",
                          "valid_until", "fit", "holdout", "min_valid",
                          "max_sync_us", "limit_source"))
    plan.update({"algorithm": "fishbot-v1", "outliers": "retain_all",
                 "limits": dict.fromkeys((*LIMITS[kind], "invalid_fraction")),
                 "scope": scope})
    revision = {"plan": plan, "fit_sha256": None, "holdout_sha256": None,
                "review": None, "revocation": None}
    capture = {
        "version": 1, "scope": scope, "capture_id": None, "operator": None,
        "plan_sha256": None, "captured_at": None, "telemetry": None,
        "clock": dict.fromkeys(("method", "offset_us", "uncertainty_us")),
        "instrument": {
            "id": None, "source": None, "calibrated_at": None,
            "valid_until": None, "uncertainty": dict.fromkeys(UNITS[kind])
        },
        "samples": []
    }
    return {
        "package": {"version": 1, "revisions": [revision]},
        "capture": capture,
        "telemetry": {"manifest_sha256": None, "segment": None},
        "sample": dict.fromkeys(("t_us", "ref_us", "status",
                                 *FIELDS[kind].split())),
        "review": dict.fromkeys(("candidate_sha256", "reviewer", "at",
                                "decision", "notes")),
        "revocation": dict.fromkeys(("review_sha256", "by", "at", "reason",
                                    "impact"))
    }


def run(args):
    if args.action == "template":
        return template(args.kind), 0
    if args.action == "inspect":
        from telemetry_source import inspect_archive

        return inspect_archive(args.directory), 0
    if args.action == "hash":
        raw = args.path.read_bytes()
        item = decode(raw)
        result = {"sha256": sha(raw), "canonical_sha256": digest(item)}
        if isinstance(item, dict) and item.get("revisions"):
            result["plan_sha256"] = digest(item["revisions"][-1]["plan"])
        return result, 0
    context = decode(args.context.read_bytes()) if args.context else None
    now = utc(args.as_of) if args.as_of else datetime.now(timezone.utc)
    result = assess(args.directory, now, context, args.expect_revision)
    return result, int(result["status"] not in ("reviewable", "reviewed"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="action", required=True)
    modes.add_parser("template").add_argument("kind", choices=FIELDS)
    modes.add_parser("hash").add_argument("path", type=Path)
    modes.add_parser("inspect").add_argument("directory", type=Path)
    check = modes.add_parser("validate")
    check.add_argument("directory", type=Path)
    check.add_argument("--context", type=Path)
    check.add_argument("--expect-revision")
    check.add_argument("--as-of", help="UTC YYYY-MM-DDTHH:MM:SSZ for replay")
    try:
        result, code = run(parser.parse_args())
    except EvidenceGap as exc:
        result = {"status": "evidence_insufficient", "reason": str(exc)}
        code = 1
    except (ValueError, OSError, KeyError, TypeError, ArithmeticError,
            IndexError) as exc:
        result = {"status": "invalid_format", "reason": str(exc)}
        code = 2
    print(json.dumps(result, sort_keys=True, indent=2, allow_nan=False))
    return code


if __name__ == "__main__":
    raise SystemExit(main())
