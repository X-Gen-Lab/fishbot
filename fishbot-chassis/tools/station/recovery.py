"""Evidence and reset checks for one explicitly requested 4WD V2 restart."""

import os
import secrets
import time

from ..telemetry.archive import line


USB = "1a86:7523"
TIMEOUT = 5.
PROFILE = ("device_id", "board", "fw", "sdk", "git", "config", "mode",
           "period_us", "commissioned")


def output_off(s):
    """Encoder and SDK observations only. No inference of physical current."""
    return (s["boot"] == 3 and s["fresh"] and not s["quality"]
            and s["raw_valid"] == 15 and s["commit_valid"]
            and s["disabled"] and s["off_requested"] and not s["permitted"]
            and not any(s["applied_ticks"])
            and not any(s[k] for k in (
                "off_failed", "timing_failed", "off_failed_mask",
                "write_failed_mask", "fault_write_mask", "write_mask")))


def consistent(i, h, s):
    """Identity and health transmit once per second on the device clock."""
    if not i or not h or not s or not output_off(s):
        return False
    return (i["mode"] == 1 and i["board"] == "4WD V2" and i["device_id"]
            and i["period_us"] == 10000 and i["git"] != "unknown"
            and not any(h[k] for k in (
                "timing_faults", "driver_off_failures", "off_failures",
                "missed", "overrun", "cause", "cleanup", "watchdog"))
            and all(r["boot_id"] == s["boot_id"]
                    and r["segment"] == s["segment"] and not r["quality"]
                    and abs(r["tx_us"] - s["tx_us"]) < 1500000
                    for r in (i, h)))


def archive(out, adapter, identity, health, sample, last_drive):
    """Finish writing the fault evidence before the device loses it."""
    path = out / (time.strftime("recovery-%Y%m%d-%H%M%S")
                  + "-" + secrets.token_hex(4))
    path.mkdir(parents=True)
    data = line(dict(adapter=adapter, identity=identity, sample=sample,
                     health=health, last_drive=last_drive))
    with (path / "before.json").open("xb") as stream:
        if stream.write(data) != len(data):
            raise OSError("复位前故障归档不完整")
        stream.flush()
        os.fsync(stream.fileno())


def pulse(device):
    """One 100 ms RTS pulse, with DTR inactive. Never write a motion frame."""
    try:
        device.rts = True
        time.sleep(.1)
    finally:
        device.rts = False
