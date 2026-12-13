"""Boot the application in the S3 model with zero physical device access."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check(text):
    require("mode=observe commissioned=0 period_us=10000" in text,
            "missing product startup identity")
    require("drive: open=1" in text and "sensing: resources=0 service=1" in text,
            "expected drive and degraded service")
    require(not re.search(r"Guru Meditation|abort\(\)|assert failed|"
                          r"timing: first=|overrun=[1-9]|watchdog got triggered|"
                          r"commissioned=[1-9]|write=[1-9]|off_failed=[1-9]|"
                          r"timing_faults=[1-9]|missed=[1-9]|reason=[1-9]|"
                          r"control: state=[2-9]", text), "fault or unsafe state")
    frames = text.split("chassis: boot=3 ")
    cycles = []
    for i, frame in enumerate(frames[1:], 1):
        if i == len(frames) - 1 and "timing: wake_us=" not in frame:
            break  # stdout can end mid-line at the external stop
        stamp = re.match(r"n=(\d+) fresh=1 missed=0 ", frame)
        require(stamp, "stale snapshot or invalid release")
        cycles.append(int(stamp[1]))
        for evidence in ("control: state=1 reason=0 ", "commissioned=0 write=0",
                         "drive: off_requested=1 disabled=1 off_failed=0",
                         "off_failures=0 hw_api_failures=0 off_mask=0",
                         "sensing: imu=1 kind=0", "battery=2 ", "overrun=0"):
            require(evidence in frame, f"cycle {cycles[-1]} missing {evidence}")
    require(len(cycles) >= 3 and cycles[-1] > 150 and
            all(a < b for a, b in zip(cycles, cycles[1:])), "no progress")
    return cycles


def run(build, log):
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
    cycles = check(text)
    for old, bad in (("disabled=1", "disabled=0"), ("write=0", "write=8"),
                     ("missed=0", "missed=1"), ("battery=2", "battery=0")):
        try:
            check(text.replace(old, bad))
        except ValueError:
            continue
        raise ValueError("undetected mutation: " + bad)
    print(f"PASS virtual Observe: {len(cycles)} reports, cycles "
          f"{cycles[0]}..{cycles[-1]}, 4 rejected mutations, log={log}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=Path("build"))
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    run(args.build, args.log)
