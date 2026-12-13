"""Boot the application in the S3 model with zero physical device access."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

import configure
import sdk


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
    generated = configure.render(inputs, commit)
    for name in ("profile.h", "profile.sha256"):
        require((build / "generated" / name).read_bytes() == generated[name].encode(),
                f"stale or inconsistent {name}")
    return commit, configure.digest(inputs)


def check(text, commit, profile):
    # Reject unsafe evidence even if the outer timeout cut a report short.
    require(not re.search(r"Guru Meditation|abort\(\)|assert failed|"
                          r"timing: first=|watchdog got triggered|"
                          r"control: state=[2-9]|(?:write|write_fail_mask|"
                          r"off_failed|off_failures|off_mask|hw_api_failures|"
                          r"commissioned|timing_faults|missed|reason|overrun)"
                          r"=[1-9]", text), "fault or unsafe state")
    # Parse only product diagnostics. Driver logs can interleave on CPU0.
    records = re.findall(r"^I \(\d+\) ((?:board|chassis|control|drive|sensing|"
                         r"timing): [^\r\n]*)\r?\n", text, re.M)
    startup = [
        f"board: 4WD V2 fw=1.0.0 sdk=v6.1.1 i2c=1 config={profile}",
        f"board: source={commit}",
        "chassis: mode=observe commissioned=0 period_us=10000",
        "drive: open=1", "sensing: resources=0 service=1",
    ]
    require(records[:len(startup)] == startup, "incorrect startup or identity")
    reports = records[len(startup):]
    cycles = []
    for pos in range(0, len(reports), 6):
        frame = reports[pos:pos + 6]
        boot = pos == 0 and frame[0].startswith("chassis: boot=2 ")
        state = 0 if boot else 1
        stamp = re.fullmatch(
            rf"chassis: boot={2 + state} n=(\d+) fresh={state} missed=0 "
            r"max_us=\d+ stack=\d+ heap_min=\d+ largest=\d+", frame[0])
        require(stamp, f"invalid release: {frame[0]}")
        cycle = int(stamp[1])
        fields = (
            rf"control: state={state} reason=0 wheel=0 commissioned=0 write=0 "
            r"first_write=0 timing_faults=0",
            rf"drive: off_requested={state} disabled={state} off_failed=0 "
            r"off_failures=0 hw_api_failures=0 off_mask=0 write_fail_mask=0",
            r"sensing: imu=1 kind=0 sonar=\d+ battery=[12] led_failed=[01]"
            if boot else r"sensing: imu=1 kind=0 sonar=\d+ battery=2 led_failed=0",
            r"timing: observations=\d+ p50_us=\d+ p95_us=\d+ p99_us=\d+ overrun=0",
            r"timing: wake_us=\d+ sample_us=\d+ compute_us=\d+ commit_us=\d+ "
            r"copy_us=\d+",
        )
        for pattern, line in zip(fields, frame[1:]):
            require(re.fullmatch(pattern, line), f"cycle {cycle}: {line}")
        # The external timeout may interrupt only the final report. Verify
        # its complete lines above, but never count it as liveness evidence.
        if not boot and len(frame) == 6:
            cycles.append(cycle)
    require(len(cycles) >= 3 and cycles[-1] > 150 and
            all(a < b for a, b in zip(cycles, cycles[1:])), "no progress")
    return cycles


def challenge(text, commit, profile):
    def corrupt(value):
        return ("0" if value[0] != "0" else "1") + value[1:]

    changes = [
        (commit, corrupt(commit)), (profile, corrupt(profile)),
        ("disabled=1", "disabled=0"), (" write=0", " write=8"),
        ("missed=0", "missed=1"), ("battery=2", "battery=0"),
        ("write_fail_mask=0", "write_fail_mask=1"),
        (" write_fail_mask=0", ""), ("hw_api_failures=0", "hw_api_failures=1"),
        ("first_write=0", "first_write=4"),
    ]
    before, marker, running = text.partition("chassis: boot=3 ")
    for old, bad in changes:
        # Damage just one operating frame. Adjacent healthy reports must
        # not repair missing or corrupted evidence.
        modified = (text.replace(old, bad, 1) if old in (commit, profile)
                    else before + marker + running.replace(old, bad, 1))
        require(modified != text, f"mutation not applied: {old}")
        try:
            check(modified, commit, profile)
        except ValueError:
            continue
        raise ValueError(f"undetected mutation: {old}")
    return len(changes)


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
    text = log.read_text(errors="replace")
    cycles = check(text, commit, profile)
    rejected = challenge(text, commit, profile)
    print(f"PASS virtual Observe: {len(cycles)} reports, cycles "
          f"{cycles[0]}..{cycles[-1]}, {rejected} rejected mutations, log={log}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=Path("build"))
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    run(args.build, args.log)
