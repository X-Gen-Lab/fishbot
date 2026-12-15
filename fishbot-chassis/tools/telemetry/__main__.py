"""Command line entry point. Only capture --port opens a serial device."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re
import shutil
import sys
from uuid import uuid4

from . import SCHEMA, VERSION
from .archive import digest, finish, write_json
from .capture import ports, receive
from .export import frame_index, normalize
from .replay import Window, decode, restore, view


def _positive(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(text)
    return value


def _args(argv):
    parser = argparse.ArgumentParser(prog="python -m tools.telemetry")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("ports", help="list adapters without opening them")
    output = argparse.ArgumentParser(add_help=False)
    output.add_argument("--out", required=True, type=Path, help="new folder")
    output.add_argument("--chunk-size", type=int, default=512)
    capture = commands.add_parser("capture", parents=[output])
    source = capture.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="port name or auto")
    source.add_argument("--input", help="raw file path or - for stdin")
    capture.add_argument("--origin", default="unknown",
                         choices=["unknown", "mock", "sil", "qemu",
                                  "recording", "synthetic"])
    capture.add_argument("--seconds", type=_positive)
    capture.add_argument("--retries", type=int, default=2)
    capture.add_argument("--usb", type=str.lower, help="VID:PID in hex")
    capture.add_argument("--serial-number")
    capture.add_argument("--location")
    capture.add_argument("--device-id", type=str.lower,
                         help="expected 32 hex digits in FB1 identity")
    for command in ("replay", "analyze", "export"):
        offline = commands.add_parser(command, parents=[output])
        offline.add_argument("archive", type=Path)
        offline.add_argument("--segment", type=int)
        offline.add_argument("--from-us", type=int)
        offline.add_argument("--to-us", type=int)
        if command == "analyze":
            offline.add_argument("--references", type=Path)
        if command == "replay":
            pace = offline.add_mutually_exclusive_group()
            pace.add_argument("--step", action="store_true")
            pace.add_argument("--speed", type=_positive)
    args = parser.parse_args(argv)
    if args.command == "ports":
        return args
    if not 1 <= args.chunk_size <= 65536:
        parser.error("--chunk-size must be 1..65536")
    if args.command == "capture":
        if any(value == "" for value in (args.port, args.input, args.usb,
                                         args.device_id, args.location,
                                         args.serial_number)):
            parser.error("empty input or serial selector")
        if args.device_id and not re.fullmatch("[0-9a-f]{32}", args.device_id):
            parser.error("invalid --device-id")
        if args.usb and not re.fullmatch("[0-9a-f]{4}:[0-9a-f]{4}", args.usb):
            parser.error("invalid --usb")
        if not 0 <= args.retries <= 10:
            parser.error("--retries must be 0..10")
        if not args.port and any((args.usb, args.serial_number,
                                  args.location, args.seconds)):
            parser.error("serial options require --port")
        if args.port and args.seconds is None:
            args.seconds = 60
    elif (any(n is not None and n < 0 for n in
              (args.segment, args.from_us, args.to_us))
          or (args.to_us is not None and args.to_us <= (args.from_us or 0))):
        parser.error("expected non-negative segment and increasing TX window")
    return args


def _now():
    return datetime.now(timezone.utc).isoformat()


def _process(args):
    from .analysis import analyze

    out = args.out
    capture = args.command == "capture"
    if capture:
        source = "serial" if args.port else (
            "stdin" if args.input == "-" else "file")
        out.mkdir(parents=True)
        data = dict(schema=SCHEMA, capture_id=str(uuid4()), source=source,
                    origin=args.origin, source_errors=[], connections=[],
                    device_id=args.device_id, started_at=_now(),
                    seconds=args.seconds)
        if args.port:
            data["serial"] = dict(port=args.port, baudrate=115200,
                                  framing="8N1", retries=args.retries,
                                  usb=args.usb, location=args.location,
                                  serial_number=args.serial_number)
        if source == "file":
            data["input_name"] = Path(args.input).name
    else:
        data = restore(args.archive, out)
        data.pop("references", None)
    window = (None, None, None) if capture else (
        args.segment, args.from_us, args.to_us)
    data.update(operation=args.command, tool_version=VERSION,
                chunk_size=args.chunk_size, complete=False, files={},
                reasons=["unfinished"], window=dict(zip(
                    ("segment", "from_us", "to_us"), window)))
    write_json(out / "manifest.json", data)
    if capture:
        receive(args, data)
        data["finished_at"] = _now()
    normalize(out, decode(out, args.chunk_size), data)
    selected = Window(out, *window)
    frame_index(out, selected)
    references = None
    if getattr(args, "references", None):
        references = out / "references.csv"
        shutil.copyfile(args.references, references)
        data["references"] = digest(references)
    analyze(Window(out, *window, context=True), out,
            references=references)
    finish(out, data)
    if args.command == "replay" and (args.step or args.speed):
        view(selected, args.speed, args.step)
    print(json.dumps(dict(capture_id=data["capture_id"], out=str(out),
                          complete=data["complete"], reasons=data["reasons"],
                          codes=data["quality_codes"],
                          bytes=data["files"]["raw.bin"]["size"]),
                     sort_keys=True))
    return int(not data["complete"])


def main(argv=None):
    args = _args(argv)
    try:
        if args.command == "ports":
            print(json.dumps(ports(), sort_keys=True))
            return 0
        return _process(args)
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
        print(f"{args.command}: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
