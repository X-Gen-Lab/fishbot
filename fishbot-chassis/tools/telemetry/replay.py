"""Replay arrival boundaries with the exact same decoder as live capture."""
import json
from pathlib import Path
import shutil
import time

from .archive import digest, verify


def restore(path: Path, out: Path):
    """Keep the source archive intact. Reprocess only verified raw inputs."""
    source = digest(path / "manifest.json")
    data = verify(path)
    if digest(path / "manifest.json") != source:
        raise ValueError("manifest changed during verification")
    out.mkdir(parents=True)
    for name in ("raw.bin", "arrival.jsonl"):
        shutil.copyfile(path / name, out / name)
        if digest(out / name) != data["files"][name]:
            raise ValueError(f"source changed during replay: {name}")
    data["parent_manifest"] = source
    return data


def decode(out, chunk_size):
    from .protocol import Decoder

    decoder = Decoder()
    stamp = -1
    with ((out / "raw.bin").open("rb") as raw,
          (out / "arrival.jsonl").open("rb") as arrivals):
        for row in arrivals:
            item = json.loads(row)
            length = item["length"]
            event = item["event"]
            if (type(item["offset"]) is not int or item["offset"] != raw.tell()
                    or type(item["host_ns"]) is not int
                    or item["host_ns"] < stamp
                    or type(length) is not int or length < 0
                    or (event == "data") != (length > 0)
                    or event not in ("data", "open", "disconnect",
                                     "interrupted", "error")):
                raise ValueError("invalid arrival index")
            stamp = item["host_ns"]
            if event == "disconnect":
                yield from decoder.disconnect()
            while length:
                buf = raw.read(min(length, chunk_size))
                if not buf:
                    raise ValueError("raw data shorter than arrival index")
                length -= len(buf)
                yield from decoder.feed(buf)
        if raw.read(1):
            raise ValueError("unindexed trailing raw data")
    yield from decoder.finish()


def _timestamp(row):
    if "device_log_ms" in row:
        return row["device_log_ms"] * 1000
    return row.get("tx_us")


class Window:
    """Select TX timestamps. Analysis also needs delayed fault evidence."""

    def __init__(self, out, segment, start, end, context=False):
        self.path = out / "records.jsonl"
        self.segment = segment
        self.start = start
        self.end = end
        self.context = context

    def _inside(self, stamp):
        return (stamp is not None
                and (self.start is None or self.start <= stamp)
                and (self.end is None or stamp < self.end))

    def __iter__(self):
        seen = set()
        previous = None
        with self.path.open("rb") as rows:
            for row in rows:
                record = json.loads(row)
                number = record["segment"]
                if self.segment is not None and self.segment != number:
                    continue
                if self.start is None and self.end is None:
                    yield record
                    continue
                kind = record["kind"]
                stamp = _timestamp(record)
                inside = self._inside(stamp)
                if kind != "error" and stamp is not None:
                    previous = number if inside else None
                if self.context and kind == "event":
                    # FIFO data may be sent well after the measurement.
                    # Also use hidden events to break unsafe sample pairs.
                    record["_context"] = not self._inside(record["at_us"])
                    record["_tx_inside"] = inside
                    yield record
                elif inside or (kind == "error" and stamp is None
                                and previous == number):
                    yield record
                elif self.context and (number, kind) not in seen:
                    if kind in ("identity", "legacy_identity"):
                        record["_context"] = True
                    elif (kind == "health" and record["first_fault"]
                          and self._inside(record["first_done"])):
                        record["_first_only"] = True
                    else:
                        continue
                    seen.add((number, kind))
                    yield record


def view(records, speed, step):
    """Viewer pacing has no effect on archive content or decoder timing."""
    prior = None
    for row in records:
        if row["kind"] == "log":
            continue
        tx = _timestamp(row)
        segment = row["segment"]
        if (speed and prior and segment == prior[0] and tx is not None
                and tx > prior[1]):
            time.sleep((tx - prior[1]) / 1e6 / speed)
        print(json.dumps(row, sort_keys=True), flush=True)
        if tx is not None:
            prior = segment, tx
        if step:
            try:
                input()
            except EOFError:
                break
