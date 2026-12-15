"""Receive first, decode later. The serial adapter never sends bytes."""
from contextlib import nullcontext
import os
from pathlib import Path
import sys
import time

from .archive import line


def _serial():
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as exc:
        raise ValueError("serial capture requires pyserial==3.5") from exc
    return serial, list_ports


def ports():
    _, listing = _serial()
    result = []
    for p in sorted(listing.comports(), key=lambda x: x.device):
        usb = (f"{p.vid:04x}:{p.pid:04x}"
               if p.vid is not None and p.pid is not None else None)
        result.append(dict(port=p.device, usb=usb, location=p.location,
                           serial_number=p.serial_number))
    return result


def select_port(args, bound):
    """Follow a moved adapter only by its serial number or physical path."""
    criteria = {key: getattr(args, key) for key in
                ("usb", "serial_number", "location")}
    if bound:
        criteria.update({k: bound[k] for k in criteria if bound[k]})
        if not (bound["serial_number"] or bound["location"]):
            criteria["port"] = bound["port"]
    elif args.port != "auto":
        criteria["port"] = args.port
    possible = [port for port in ports()
                if all(not value or port[k] == value
                       for k, value in criteria.items())]
    if len(possible) > 1:
        raise ValueError("ambiguous port selection")
    if not possible:
        raise OSError("no matching serial port")
    return possible[0]


def _open(port):
    serial, _ = _serial()
    receiver = serial.Serial(port=None, baudrate=115200, bytesize=8,
                             parity="N", stopbits=1, timeout=0.05,
                             xonxoff=False, rtscts=False, dsrdtr=False,
                             exclusive=True)
    receiver.port = port
    receiver.dtr = False
    receiver.rts = False
    try:
        receiver.open()
    except BaseException:
        receiver.close()
        raise
    return receiver


def _serial_data(args):
    """Generate (event, bytes, details). Never retry a consumer IO failure."""
    bound = None
    stop = time.monotonic() + args.seconds
    for attempt in range(args.retries + 1):
        receiver = None
        try:
            port = select_port(args, bound)
            receiver = _open(port["port"])
            bound = port
            yield "open", b"", port
            partial = False
            while True:
                now = time.monotonic()
                # Keep the entire last read. If it stops mid-line, wait
                # at most 250 ms for a terminator, reading single bytes.
                if now >= stop and (not partial or now >= stop + 0.25):
                    return
                block = receiver.read(1 if now >= stop else args.chunk_size)
                if block:
                    partial = not block.endswith(b"\n")
                    yield "data", block, {}
        except OSError as exc:
            event = "disconnect" if receiver else "error"
            yield event, b"", {"message": str(exc), "attempt": attempt}
        finally:
            if receiver is not None:
                receiver.close()
        if attempt == args.retries or time.monotonic() >= stop:
            return
        time.sleep(min(0.5, max(0, stop - time.monotonic())))


def _file_data(args):
    source = (nullcontext(sys.stdin.buffer) if args.input == "-"
              else Path(args.input).open("rb"))
    with source as stream:
        while block := stream.read(args.chunk_size):
            yield "data", block, {}


def _append(raw, index, event, block=b"", details=None):
    stamp = time.monotonic_ns()
    offset = raw.tell()
    if block and raw.write(block) != len(block):
        raise OSError("short write on raw.bin")
    record = line(dict(event=event, offset=offset, length=len(block),
                       host_ns=stamp, **(details or {})))
    if index.write(record) != len(record):
        raise OSError("short write on arrival.jsonl")


def receive(args, manifest):
    """Never overwrite prior evidence. Keep bytes even on interruption."""
    out = args.out
    data = _serial_data(args) if args.port else _file_data(args)
    with ((out / "raw.bin").open("xb", buffering=0) as raw,
          (out / "arrival.jsonl").open("xb", buffering=0) as index):
        try:
            for event, block, details in data:
                _append(raw, index, event, block, details)
                if event == "open":
                    manifest["connections"].append(details)
                if event in ("disconnect", "error"):
                    manifest["source_errors"].append(event)
        except KeyboardInterrupt:
            manifest["source_errors"].append("interrupted")
            _append(raw, index, "interrupted")
        finally:
            data.close()
        os.fsync(raw.fileno())
        os.fsync(index.fileno())
