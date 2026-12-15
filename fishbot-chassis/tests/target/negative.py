"""Corrupt one observation at a time, in memory, never the native build."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
import re

import verify as v


def exercise(build):
    rejected = []

    def reject(label, message, check, *args):
        try:
            check(*args)
        except ValueError as exc:
            if message not in str(exc):
                raise
            rejected.append(label)
        else:
            raise AssertionError(f"undetected change: {label}")

    def read(name):
        return json.loads((build / name).read_bytes())

    desc = read("project_description.json")
    root = Path(desc["project_path"])
    sources = v.graph(desc, root, build)
    bad = deepcopy(desc)
    bad["build_component_info"]["control"]["priv_reqs"].append("drive")
    reject("back edge", "dependency contract", v.graph, bad, root, build)
    bad = deepcopy(desc)
    bad["build_component_info"]["chassis"]["priv_reqs"].remove("esp_driver_uart")
    reject("missing serial dependency", "dependency contract", v.graph, bad,
           root, build)
    reject("wrong chip", "target", v.graph, dict(desc, target="esp32"), root, build)
    reject("old project", "project_version", v.graph,
           dict(desc, project_version="1.0.0"), root, build)

    commands = read("compile_commands.json")
    link = (build / f"{v.APP}.map").read_text()
    v.units(commands, sources, build, link)
    pcnt = next(e for e in commands if e["file"].endswith("/pulse_cnt.c"))
    original = pcnt["command"]
    pcnt["command"] = original.replace("-fwrapv", "-fno-wrapv")
    reject("counter overflow", "requires -fwrapv", v.units, commands, sources,
           build, link)
    pcnt["command"] = original
    reject("SIL", "unexpected source", v.units, commands + [
        {"file": str(root / "tests/sil/plant.c")}], sources, build, link)
    reject("policy object", "linked product", v.units, commands, sources, build,
           link.replace("observe.c.obj", "substitute.c.obj"))
    missing = [e for e in commands if not e["file"].endswith("/drive/observe.c")]
    reject("missing compilation", "compile database", v.units, missing, sources,
           build, link)
    missing = [e for e in commands
               if not e["file"].endswith("/chassis/telemetry.c")]
    reject("missing encoder", "compile database", v.units, missing, sources,
           build, link)
    for component, unit in (("drive", "permit"), ("chassis", "serial"),
                            ("chassis", "command")):
        missing = [e for e in commands
                   if not e["file"].endswith(f"/{component}/{unit}.c")]
        reject(f"missing {unit}", "compile database", v.units, missing,
               sources, build, link)
        reject(f"substitute {unit}", "linked product", v.units, commands,
               sources, build, link.replace(f"lib{component}.a({unit}.c.obj)",
                                            f"lib{component}.a(substitute.c.obj)"))

    defaults = sum(((root / f"sdkconfig.defaults{suffix}").read_text().splitlines()
                    for suffix in ("", ".esp32s3")), [])
    lines = (root / "sdkconfig").read_text().splitlines()
    effective = read("config/sdkconfig.json")
    v.config(lines, effective, defaults)
    reject("tick", "FREERTOS_HZ", v.config, lines,
           dict(effective, FREERTOS_HZ=100), defaults)
    reject("M3 USB", "USJ_ENABLE", v.config,
           lines + ["CONFIG_USJ_ENABLE_USB_SERIAL_JTAG=y"], effective, defaults)

    args = (build / "flash_args").read_text()
    flash = read("flasher_args.json")
    v.recipe(args, flash)
    reject("offset", "flash recipe", v.recipe, args.replace("0x0 ", "0x1000 "), flash)
    table = (build / v.TABLE).read_bytes()
    v.partitions(table)
    for pos in (40, 88):
        data = bytearray(table)
        data[pos] ^= 1
        reject(f"partition {pos}", "partition", v.partitions, data)

    app = (build / f"{v.APP}.bin").read_bytes()
    elf = build / f"{v.APP}.elf"
    profile = (build / "generated/profile.sha256").read_text().strip()
    header = (build / "generated/profile.h").read_text()
    stamp = re.search(r'#define FB_SOURCE_COMMIT "([^"]+)"', header)[1]
    v.image(app)
    v.application(app, elf.read_bytes(), stamp, profile)
    old = app[:48] + b"1.0.0" + app[53:-32]
    old += sha256(old).digest()
    v.image(old)
    reject("old firmware", "descriptor", v.application, old, elf.read_bytes(),
           stamp, profile)
    reject("corrupt image", "digest", v.image, app[:-1])
    reject("app budget", "image size", v.image, app.ljust(0x180001, b"\0"))
    reject("ELF identity", "descriptor", v.application, app, b"other", stamp, profile)
    reject("source SHA", "stamp", v.application, app, elf.read_bytes(), "0" * 40, profile)
    reject("profile SHA", "stamp", v.application, app, elf.read_bytes(), stamp, "1" * 64)

    names = {line.split()[-1] for line in v.run(
        "xtensa-esp-elf-nm", "--defined-only", elf).splitlines() if line}
    write, policy = (v.run("xtensa-esp-elf-objdump", "--disassemble=" + name, elf)
                     for name in ("fb_drive_write", "fb_drive_accept_duty"))
    v.interlock(names, write, policy)
    reject("missing events", "missing symbols", v.interlock,
           names - {"fb_telemetry_event"}, write, policy)
    for symbol in ("fb_serial_start", "fb_command_decode", "fb_command_fresh",
                   "fb_drive_commit", "fb_drive_commit_valid", "fb_chassis_stop",
                   "fb_chassis_enable", "fb_chassis_drive", "uart_read_bytes",
                   "uart_driver_install"):
        reject(f"missing {symbol}", "missing symbols", v.interlock,
               names - {symbol}, write, policy)
    reject("gate reference", "interlock", v.interlock, names,
           write.replace("fb_drive_accept_duty", "other"), policy)
    reject("unused gate", "interlock", v.interlock, names,
           write.replace("beqz", "bnez"), policy)
    reject("nonzero duty", "duty policy", v.interlock, names, write,
           policy.replace("a12, 0", "a12, 1"))
    reject("SIL linkage", "simulation", v.interlock, names | {"fb_plant"},
           write, policy)
    commit, permit = v.drive_code(elf)
    v.serial_interlock(commit, permit)
    for name in ("fb_drive_write", "fb_drive_commit_valid", "esp_timer_get_time"):
        reject(f"lost {name} call", "output permit", v.serial_interlock,
               commit.replace(f"<{name}>", "<other>", 1), permit)
    reject("inverted permit", "output permit", v.serial_interlock,
           commit.replace("beqz", "bnez"), permit)
    for name in ("s_epoch_active", "s_epoch", "apply", "all_low"):
        reject(f"lost {name}", "epoch, shutdown", v.serial_interlock,
               commit.replace(f"<{name}>", "<other>"), permit)
    marker = "<apply>"
    before, after = commit.split(marker)
    reject("lost final deadline", "epoch, shutdown", v.serial_interlock,
           before + marker + after.replace("esp_timer_get_time", "other"),
           permit)
    for label, before, after in (
            ("truncated epoch", "a2, a2, a3", "a2, a2, a2"),
            ("negative clock", "srai", "srli"),
            ("expired permit", "bltu", "bgeu"),
            ("borrow", "saltu", "sub"),
            ("long permit", "(3d090 ", "(3d091 ")):
        reject(label, "deadline policy", v.serial_interlock, commit,
               permit.replace(before, after))
    reject("brownout origin", "IRAM definition", v.verify_path, elf,
           link.replace("libesp_system.a(reset_reason.c.obj)", "substitute"),
           root / "sdkconfig")
    print(f"PASS {len(rejected)} rejected target mutations:", ", ".join(rejected))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    exercise(parser.parse_args().build.resolve())
