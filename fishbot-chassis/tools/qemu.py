"""Boot the application in the S3 model with zero physical device access."""
import argparse
import base64
from collections import Counter
from pathlib import Path
import re
import struct
import subprocess
import tempfile
import zlib

import configure
import sdk
from telemetry.protocol import decode_line

VERSION = "1.1.0"
PERIOD_US = 10000


def require(ok, message):
    if not ok:
        raise ValueError(message)


def identity(build):
    desc = configure.decode(build / "project_description.json")
    root = Path(desc["project_path"])
    commit = subprocess.check_output(["git", "rev-parse", "--verify", "HEAD"],
                                     text=True, cwd=root).strip()
    require(re.fullmatch("[0-9a-f]{40}", commit), "unknown source commit")
    inputs = {k: configure.decode(root / f"config/{k}.json") for k in configure.NAMES}
    require(inputs["chassis"]["mode"] == "serial" and
            inputs["calibration"]["commissioned"] is False,
            "unexpected product mode or calibration approval")
    generated = configure.render(inputs, commit)
    for name in ("profile.h", "profile.sha256"):
        require((build / "generated" / name).read_bytes() == generated[name].encode(),
                f"stale or inconsistent {name}")
    return commit, configure.digest(inputs)


def frames(text):
    # Only the final unterminated line may have been cut by the timeout.
    # Use the strict decoder, never the recovery path of a serial capture.
    for match in re.finditer(r"^[^\n]*@FB[^\n]*\n", text, re.M):
        line = match[0][:-1].removesuffix("\r")
        try:
            row = decode_line(line.encode("ascii"))
        except ValueError as exc:
            raise ValueError(f"invalid FB1 line at {match.start()}") from exc
        yield match.start(), line, row


def sample(row):
    # The first accepted counter baseline cannot yet supply odometry.
    baseline = row["cycle"] == 1
    require(row["cycle"] > 0 and row["boot"] == (2 if baseline else 3)
            and row["state"] == 1 and row["wakes"] == 1
            and row["raw_valid"] == 15
            and row["valid"] == (0 if baseline else 15)
            and row["odom_valid"] == (not baseline)
            and row["fresh"] and row["commit_valid"]
            and row["off_requested"] and row["disabled"]
            and not any(row[key] for key in (
                "reason", "failed_wheel", "write_mask", "fault_write_mask",
                "off_failed_mask", "write_failed_mask", "off_failed",
                "timing_failed", "commissioned", "permitted",
                "physical_off_confirmed", "imu_fused"))
            and not any(row["applied_ticks"]), "unexpected FB1 drive state")
    require(0 < row["release"] <= row["start"] <= row["end"]
            <= row["sample_us"] <= row["tx_us"]
            and row["tx_us"] - row["sample_us"] < 150000
            and row["end"] == row["previous"]
            and row["end"] - row["start"] <= 1000
            and row["sample_us"] - row["release"] < PERIOD_US
            and row["commit_us"] <= row["sample_us"] - row["end"],
            "invalid FB1 sample timing")
    # The first control publication can precede the service's first poll.
    # Only that baseline may have the exact unpublished sensor sentinel.
    statuses = row["imu_status"], row["sonar_status"], row["battery_status"]
    pending = (baseline and statuses == (1, 1, 1) and row["led_failed"]
               and not any(row[key] for key in (
                   "imu_us", "sonar_us", "battery_us", "imu_seq",
                   "sonar_seq", "battery_seq", "echo_reason")))
    # No physical encoders, ADC, transducer or I2C slave in this model.
    require(not any(row["raw_counts"]) and not any(row["measured"])
            and row["imu_kind"] == 0 and row["sensor_valid"] == 0
            and (pending or (row["imu_status"] in (1, 6)
                             and row["sonar_status"] in (2, 3, 6)
                             and row["battery_status"] == 2
                             and not row["led_failed"])),
            "invalid virtual sensor reading")


def health(row):
    require(not any(row[key] for key in (
        "missed", "overrun", "off_failures", "driver_off_failures",
        "timing_faults", "faults", "events_dropped", "first_cycle",
        "first_wakes", "first_release", "first_start", "first_end",
        "first_prior", "first_done", "cause", "cleanup", "watchdog",
        "first_valid", "first_reason", "first_fault"))
        and not any(row["first_counts"]), "FB1 fault or lost event")
    require(row["observations"] == row["cycle"] > 0
            and row["worst_us"] < PERIOD_US and row["span_us"] <= 1000
            and 0 < row["p50_us"] <= row["p95_us"] <= row["p99_us"] <= PERIOD_US
            and all(row[key] > 0 for key in (
                "stack", "service_stack", "diag_stack", "heap_min", "largest")),
            "invalid FB1 health statistics")


def check_frames(text, commit, profile, reports):
    expected = dict(device_id=None, git=commit, config=profile, fw=VERSION,
                    sdk="v6.1.1", board="4WD V2", period_us=PERIOD_US,
                    mode=1, commissioned=False)
    counts = Counter()
    timeline = list(reports)
    slots = [(pos, "text") for pos, _, _ in reports]
    sources = set()
    boot = tx = cycle = 0
    epoch = None
    for seq, (pos, _, row) in enumerate(frames(text), 1):
        kind = row["kind"]
        counts[kind] += 1
        if seq == 1:
            boot = row["boot_id"]
            require(boot and kind == "identity", "missing initial FB1 identity")
        require(row["boot_id"] == boot and row["frame_seq"] == seq
                and row["tx_us"] >= tx, "FB1 sequence or clock discontinuity")
        tx = row["tx_us"]
        if kind == "identity":
            require(all(row[key] == value for key, value in expected.items()),
                    "incorrect FB1 firmware or device identity")
            slots.append((pos, kind))
        elif kind == "sample":
            sample(row)
            if epoch is None:
                epoch = row["release"] - row["cycle"] * PERIOD_US
            require(row["cycle"] > cycle
                    and row["release"] == epoch + row["cycle"] * PERIOD_US,
                    "stale FB1 sample or incorrect release grid")
            cycle = row["cycle"]
            timeline.append((pos, cycle, None))
        elif kind == "health":
            health(row)
            timeline.append((pos, row["cycle"], row["worst_us"]))
            slots.append((pos, kind))
        else:
            # QEMU has no real sensor data and no off/control fault.
            status = {4: (1, 6), 5: (2, 3, 6), 6: (2,), 7: (0, 1)}
            require(kind == "event" and row["mask"] == 0
                    and row["status"] in status.get(row["source"], ())
                    and row["event_seq"] == counts[kind]
                    and 0 < row["at_us"] <= tx, "unexpected FB1 event")
            sources.add(row["source"])

    # Three independent CPU0 reporting slots read the latest published
    # cycle. They need not be equal, but neither cycle nor peak can rewind.
    ordered = sorted(timeline)
    cycles = [n for _, n, _ in ordered]
    peaks = [peak for _, _, peak in ordered if peak is not None]
    require(cycles == sorted(cycles) and peaks == sorted(peaks),
            "FB1/text disagreement")
    # Slot order also catches an entirely missing six-line text report.
    order = ("identity", "health", "text")
    require(all(kind == order[i % 3]
                for i, (_, kind) in enumerate(sorted(slots)))
            and counts["sample"] >= len(reports) and cycle > 150
            and {4, 5, 6} <= sources, "incomplete FB1 stream")


def check(text, commit, profile):
    # Reject unsafe evidence even if the outer timeout cut a report short.
    require(not re.search(r"Guru Meditation|abort\(\)|assert failed|"
                          r"timing: first=|watchdog got triggered|"
                          r"E \(\d+\) serial: |serial: ready=0|"
                          r"control: state=[2-9]|(?:write|write_fail_mask|"
                          r"off_failed|off_failures|off_mask|hw_api_failures|"
                          r"commissioned|timing_faults|missed|reason|overrun)"
                          r"=[1-9]", text), "fault or unsafe state")
    # Parse only product diagnostics. Driver logs can interleave on CPU0.
    records = list(re.finditer(
        r"^I \(\d+\) ((?:board|chassis|control|drive|sensing|timing|serial): "
        r"[^\r\n]*)\r?\n", text, re.M))
    startup = [
        f"board: 4WD V2 fw={VERSION} sdk=v6.1.1 i2c=1 config={profile}",
        f"board: source={commit}",
        "chassis: mode=serial commissioned=0 period_us=10000",
        "drive: open=1", "sensing: resources=0 service=1",
        "serial: ready=1",
    ]
    require([r[1] for r in records[:len(startup)]] == startup,
            "incorrect startup or identity")
    reports = records[len(startup):]
    cycles = []
    timeline = []
    for pos in range(0, len(reports), 6):
        frame = [r[1] for r in reports[pos:pos + 6]]
        boot = pos == 0 and frame[0].startswith("chassis: boot=2 ")
        state = 0 if boot else 1
        stamp = re.fullmatch(
            rf"chassis: boot={2 + state} n=(\d+) fresh={state} missed=0 "
            r"max_us=(\d+) stack=\d+ heap_min=\d+ largest=\d+", frame[0])
        require(stamp, f"invalid release: {frame[0]}")
        cycle = int(stamp[1])
        require(int(stamp[2]) < PERIOD_US, "text reports a missed deadline")
        observations = r"\d+" if boot else str(cycle)
        fields = (
            rf"control: state={state} reason=0 wheel=0 commissioned=0 write=0 "
            r"first_write=0 timing_faults=0",
            rf"drive: off_requested={state} disabled={state} off_failed=0 "
            r"off_failures=0 hw_api_failures=0 off_mask=0 write_fail_mask=0",
            r"sensing: imu=1 kind=0 sonar=\d+ battery=[12] led_failed=[01]"
            if boot else r"sensing: imu=1 kind=0 sonar=\d+ battery=2 led_failed=0",
            rf"timing: observations={observations} p50_us=\d+ "
            r"p95_us=\d+ p99_us=\d+ overrun=0",
            r"timing: wake_us=\d+ sample_us=\d+ compute_us=\d+ commit_us=\d+ "
            r"copy_us=\d+",
        )
        for pattern, line in zip(fields, frame[1:]):
            require(re.fullmatch(pattern, line), f"cycle {cycle}: {line}")
        # The external timeout may interrupt only the final report. Verify
        # its complete lines above, but never count it as liveness evidence.
        if not boot and len(frame) == 6:
            cycles.append(cycle)
            timeline.append((reports[pos].start(), cycle, int(stamp[2])))
    require(len(cycles) >= 3 and cycles[-1] > 150 and
            all(a < b for a, b in zip(cycles, cycles[1:])), "no progress")
    check_frames(text, commit, profile, timeline)
    return cycles


def challenge(text, commit, profile):
    def corrupt(value):
        return ("0" if value[0] != "0" else "1") + value[1:]

    rejected = 0

    def reject(label, modified):
        nonlocal rejected
        require(modified != text, f"mutation not applied: {label}")
        try:
            check(modified, commit, profile)
        except ValueError:
            rejected += 1
            return
        raise ValueError(f"undetected mutation: {label}")

    changes = [
        (commit, corrupt(commit)), (profile, corrupt(profile)),
        ("disabled=1", "disabled=0"), (" write=0", " write=8"),
        ("missed=0", "missed=1"), ("battery=2", "battery=0"),
        ("write_fail_mask=0", "write_fail_mask=1"),
        (" write_fail_mask=0", ""), ("hw_api_failures=0", "hw_api_failures=1"),
        ("first_write=0", "first_write=4"),
    ]
    reject("old startup", text.replace(f"fw={VERSION}", "fw=1.0.0", 1))
    reject("wrong mode", text.replace("mode=serial", "mode=observe", 1))
    reject("inactive receiver", text.replace("serial: ready=1",
                                             "serial: ready=0", 1))
    reject("receiver failure", text + "\nE (5000) serial: RX failed\n")
    before, marker, running = text.partition("chassis: boot=3 ")
    reject("cycle count", before + marker + re.sub(
        r"observations=\d+", "observations=0", running, count=1))
    for old, bad in changes:
        # Damage just one operating frame. Adjacent healthy reports must
        # not repair missing or corrupted evidence.
        modified = (text.replace(old, bad, 1) if old in (commit, profile)
                    else before + marker + running.replace(old, bad, 1))
        reject(old, modified)

    lines = {name: [] for name in ("identity", "sample", "health", "event")}
    for _, line, row in frames(text):
        lines[row["kind"]].append(line)
    middle = lines["sample"][len(lines["sample"]) // 2]
    reject("deleted sample", text.replace(middle, "", 1))
    reject("missing FB1", re.sub(r"^@FB1 .*\n", "", text, flags=re.M))
    # Flip a field in one middle record and repair its CRC to exercise
    # semantic checks independently of the framing checks.
    header = struct.calcsize("<BBHQIQ")
    mode = header + struct.calcsize("<16s40s64s12s24s12sI")
    flags = header + struct.calcsize("<I5Q4I4f2I5B")
    ticks = flags + struct.calcsize("<H5B")
    mutations = [
        ("bad CRC", "sample", -1, 1),
        ("old version", "identity", header + 16 + 40 + 64 + 2, 1),
        ("legacy FB1 mode", "identity", mode, 1),
        ("false approval", "identity", mode + 1, 1),
        ("other boot", "sample", 4, 1),
        ("wrong cycle", "sample", header, 1),
        ("missing off request", "sample", flags, 1 << 4),
        ("not disabled", "sample", flags, 1 << 5),
        ("permission", "sample", flags + 1, 1 << 1),
        ("physical off", "sample", flags + 1, 1 << 2),
        ("write", "sample", flags + 3, 8),
        ("nonzero compare", "sample", ticks + 6, 1),
        ("missed", "health", header + 4, 1),
        ("event gap", "event", header, 1),
        ("virtual reading", "event", header + struct.calcsize("<IQI2B"), 1),
    ]
    for label, kind, offset, mask in mutations:
        line = lines[kind][len(lines[kind]) // 2]
        data = bytearray(base64.b64decode(line[5:], validate=True))
        data[offset] ^= mask
        if offset >= 0:
            data[-4:] = struct.pack("<I", zlib.crc32(data[:-4]))
        corrupted = "@FB1 " + base64.b64encode(data).decode("ascii")
        reject(label, text.replace(line, corrupted, 1))
    return rejected


def run(build, log):
    lock = sdk.versions()
    sdk.check_python(lock)
    version = lock["qemu-xtensa"]
    release = version.removeprefix("esp_develop_").split("_")[0]
    sdk.check_tool("qemu-system-xtensa",
                   f"QEMU emulator version {release} ({version})")
    commit, profile = identity(build)
    with tempfile.TemporaryDirectory() as work:
        flash = Path(work) / "flash.bin"
        efuse = Path(work) / "virtual-efuse.bin"
        # ESP32-S3 BLK2 bit 128, after two 24-byte blocks. The SDK constructor
        # must skip self-calibration on a model without ADC conversion events.
        efuse.write_bytes(bytes(64) + b"\x01" + bytes(959))
        subprocess.run(["esptool", "--chip", "esp32s3", "merge-bin",
                        "--output", flash, "--pad-to-size", "4MB", "0x0",
                        "bootloader/bootloader.bin", "0x8000",
                        "partition_table/partition-table.bin", "0x10000",
                        "fishbot_chassis.bin"], check=True, cwd=build)
        cmd = ["qemu-system-xtensa", "-machine", "esp32s3", "-icount",
               "shift=3,align=off,sleep=off", "-nographic", "-no-reboot",
               "-drive", f"file={efuse},if=none,format=raw,id=efuse",
               "-global", "driver=nvram.esp32s3.efuse,property=drive,value=efuse",
               "-drive", f"file={flash},if=mtd,format=raw"]
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open("wb") as out:
            try:
                result = subprocess.run(cmd, stdin=subprocess.DEVNULL,
                                        stdout=out, stderr=subprocess.STDOUT,
                                        timeout=10)
            except subprocess.TimeoutExpired:
                pass
            else:
                raise RuntimeError(f"guest terminated early {result.returncode}")
    text = log.read_bytes().decode("ascii", errors="replace")
    cycles = check(text, commit, profile)
    rejected = challenge(text, commit, profile)
    counts = Counter(row["kind"] for _, _, row in frames(text))
    print(f"PASS virtual serial idle: {len(cycles)} reports, cycles "
          f"{cycles[0]}..{cycles[-1]}, FB1 {dict(counts)}, "
          f"{rejected} rejected mutations, log={log}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=Path("build"))
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    run(args.build, args.log)
