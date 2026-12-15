"""Independent checks on IDF 6.1.1 metadata, compiled units and linked images."""
from collections import Counter
from hashlib import md5, sha256
import os
from pathlib import Path
import re
import shlex
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

from brownout import require, verify_path

APP = "fishbot_chassis"
VERSION = "1.1.0"
BOOT = "bootloader/bootloader.bin"
TABLE = "partition_table/partition-table.bin"
FLASH = {"0x0": BOOT, "0x8000": TABLE, "0x10000": APP + ".bin"}
MODE = ["--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "4MB"]
# Product-level direct dependencies. SDK-injected common requirements are
# reported separately by IDF. No SDK dependency may be declared by pure code.
GRAPH = {
    "common": ("", ""),
    "board": ("common", "esp_driver_gpio esp_driver_i2c"),
    "drive": ("common", "board esp_driver_gpio esp_driver_mcpwm "
              "esp_driver_pcnt esp_timer esp_rom"),
    "sensing": ("common", "board esp_driver_gpio esp_driver_rmt esp_adc "
                "esp_rom esp_timer freertos"),
    "motion": ("common", ""),
    "control": ("common motion", ""),
    "panel": ("common", "board esp_timer freertos log"),
    "chassis": ("common", "board drive sensing control motion panel freertos "
                "esp_timer esp_system esp_app_format heap log esp_hw_support "
                "mbedtls esp_driver_uart"),
    "main": ("", "chassis"),
}


def run(*args):
    return subprocess.check_output(args, text=True).strip()


def graph(desc, root, build):
    idf = Path(os.environ["IDF_PATH"]).resolve()
    compiler = Path(shutil.which("xtensa-esp32s3-elf-gcc")).resolve()
    for k, value in {
        "target": "esp32s3", "project_name": APP, "project_version": VERSION,
        "git_revision": "v6.1.1", "project_path": str(root),
        "build_dir": str(build), "idf_path": str(idf),
        "config_file": str(root / "sdkconfig")
    }.items():
        require(desc[k] == value, f"wrong {k}: {desc[k]}")
    require(Path(desc["c_compiler"]).resolve() == compiler, "compiler mismatch")
    nodes = desc["build_component_info"]
    require(set(filter(None, desc["build_components"])) == set(nodes),
            "inconsistent component lists")
    require(not ({"esp_wifi", "bt", "lwip", "micro_ros_espidf_component"}
                 & nodes.keys()), "unexpected network dependency")
    local = {k for k, v in nodes.items()
             if not Path(v["dir"]).resolve().is_relative_to(idf)}
    require(local == GRAPH.keys(), f"unexpected product components: {local}")
    sources = {}
    for name, (public, private) in GRAPH.items():
        node = nodes[name]
        base = root / ("main" if name == "main" else "components/" + name)
        require(Path(node["dir"]) == base and not node["managed_reqs"] and
                not node["managed_priv_reqs"] and
                set(node["reqs"]) == set(public.split()) and
                set(node["priv_reqs"]) == set(private.split()),
                f"dependency contract: {name}")
        files = {p.resolve() for p in base.rglob("*.c")}
        require(Counter(map(Path, node["sources"])) == Counter(files) and
                all(p.is_relative_to(base) for p in files),
                f"source registration: {name}")
        sources.update({p: name for p in files})
    return sources


def units(entries, sources, build, link_map):
    idf = Path(os.environ["IDF_PATH"]).resolve()
    pcnt = idf / "components/esp_driver_pcnt/src/pulse_cnt.c"
    seen = Counter()
    generated = {build / "project_elf_src_esp32s3.c", build / "x509_crt_bundle.S"}
    for entry in entries:
        path = Path(entry["file"]).resolve()
        if path in generated or (path != pcnt and path.is_relative_to(idf)):
            continue
        require(path == pcnt or path in sources, f"unexpected source: {path}")
        args = shlex.split(entry["command"])
        require(str(path) in args and "-DESP_PLATFORM" in args and
                "-O2" in args and not {"-ffast-math", "-Ofast",
                                       "-ffinite-math-only"}.intersection(args),
                f"unexpected compile flags: {path}")
        if path == pcnt:
            require("-fwrapv" in args and "-fno-wrapv" not in args and
                    "-fstrict-overflow" not in args, "PCNT requires -fwrapv")
        seen[path] += 1
    require(seen == Counter([*sources, pcnt]), "compile database mismatch")
    members = re.findall(r"^esp-idf/(\w+)/lib\1\.a\((\w+\.c)\.obj\)",
                         link_map, re.M)
    linked = Counter((k, f) for k, f in members if k in GRAPH)
    require(linked == Counter((k, f.name) for f, k in sources.items()),
            "linked product units mismatch")


def config(lines, effective, defaults):
    expected = [
        'IDF_TARGET="esp32s3"', "FREERTOS_HZ=1000", "ESP_DEFAULT_CPU_FREQ_MHZ=240",
        "ESP_CONSOLE_UART_NUM=0", "ESP_CONSOLE_UART_BAUDRATE=115200",
        'ESPTOOLPY_FLASHSIZE="4MB"', 'PARTITION_TABLE_FILENAME="partitions.csv"',
        "BOOTLOADER_OFFSET_IN_FLASH=0x0", "PARTITION_TABLE_OFFSET=0x8000",
        "PARTITION_TABLE_MD5=y", "APP_REPRODUCIBLE_BUILD=y",
        "ESP_TASK_WDT_INIT=y", "ESP_TASK_WDT_PANIC=y",
    ]
    expected.extend(x[7:] for x in defaults if x.startswith("CONFIG_"))
    for item in expected:
        key, value = item.split("=", 1)
        if value == "n":
            require(f"# CONFIG_{key} is not set" in lines, f"unset {key}")
            parsed = False
        else:
            require(f"CONFIG_{item}" in lines, f"sdkconfig: {item}")
            parsed = True if value == "y" else (
                value.strip('"') if value.startswith('"') else int(value, 0))
        require(effective[key] == parsed, f"effective configuration: {key}")
    for key in ("FREERTOS_UNICORE", "USJ_ENABLE_USB_SERIAL_JTAG",
                "ESP_CONSOLE_USB_SERIAL_JTAG_ENABLED", "SPIRAM", "BT_ENABLED"):
        require(not effective.get(key) and f"CONFIG_{key}=y" not in lines,
                f"unavailable resource: {key}")


def recipe(args, flasher):
    wanted = [x for pair in FLASH.items() for x in pair]
    require(args.split() == MODE + wanted and flasher["flash_files"] == FLASH
            and flasher["extra_esptool_args"]["chip"] == "esp32s3"
            and flasher["flash_settings"] == {
                "flash_mode": "dio", "flash_size": "4MB", "flash_freq": "80m"},
            "invalid flash recipe")
    for role, (offset, path) in zip(("bootloader", "partition-table", "app"),
                                    FLASH.items()):
        require(flasher[role] == {"offset": offset, "file": path,
                                  "encrypted": "false"}, f"invalid {role}")


def partitions(data):
    # Match both complete records, their checksum, and erased remainder.
    fmt = "<HBBII16sI"
    records = (struct.pack(fmt, 0x50aa, 1, 2, 0x9000, 0x7000, b"nvs", 0) +
               struct.pack(fmt, 0x50aa, 0, 0, 0x10000, 0x200000, b"factory", 0))
    check = b"\xeb\xeb" + b"\xff" * 14 + md5(records).digest()
    require(data == (records + check).ljust(0xc00, b"\xff"),
            "unexpected factory partition layout or checksum")


def image(data, boot=False):
    limit = 0x8000 if boot else 0x180000
    require(64 < len(data) <= limit, "image size exceeds budget")
    require(data[0] == 0xe9 and data[12:14] == b"\x09\x00" and data[23] == 1
            and sha256(data[:-32]).digest() == data[-32:],
            "invalid ESP32-S3 image or digest")


def application(data, elf, commit, profile):
    require(data[32:36] == b"2T\xcd\xab" and
            data[48:80].rstrip(b"\0") == VERSION.encode() and
            data[80:112].rstrip(b"\0") == APP.encode() and
            data[144:176].rstrip(b"\0") == b"v6.1.1" and
            data[176:208] == sha256(elf).digest(), "invalid app descriptor")
    for key in (profile, commit):
        require(key.encode() in data and key.encode() in elf,
                f"source or configuration stamp missing: {key}")


def regenerate(build):
    # Check complete binary contents, including the bootloader with no
    # app-style ELF digest. Never execute a command from a generated file.
    with TemporaryDirectory() as tmp:
        for path in (BOOT, APP + ".bin"):
            binary = build / path
            out = Path(tmp) / binary.name
            extra = [] if path == BOOT else [
                "--elf-sha256-offset", "0xb0", "--flash-mmu-page-size", "64KB"]
            run(sys.executable, "-m", "esptool", "--chip", "esp32s3",
                "elf2image", *MODE, *extra, "--min-rev-full", "0",
                "--max-rev-full", "99", "-o", out, binary.with_suffix(".elf"))
            require(binary.read_bytes() == out.read_bytes(), f"ELF drift: {path}")


def interlock(symbols, write, policy):
    required = set("""
        app_main fb_chassis_worker fb_control_step fb_plan_step fb_estimate_step
        fb_chassis_health fb_chassis_next_event fb_telemetry_identity
        fb_telemetry_sample fb_telemetry_health fb_telemetry_event
        fb_board_open fb_drive_off fb_drive_write fb_drive_accept_duty
        fb_drive_commit fb_drive_commit_valid fb_serial_start
        fb_command_decode fb_command_fresh fb_chassis_enable fb_chassis_drive
        fb_chassis_stop uart_driver_install uart_read_bytes
        fb_panel_draw fb_sensors_step mcpwm_new_timer pcnt_new_unit
        adc_oneshot_read i2c_master_transmit_receive rmt_new_rx_channel
        esp_timer_start_periodic_at
    """.split())
    require(required <= symbols, f"missing symbols: {required - symbols}")
    require(not any(s.startswith(("fb_plant", "fb_sim", "fb_ros", "xp_idf_"))
                    for s in symbols), "simulation or legacy symbols")
    require(re.search(r"call8\s+\w+ <fb_drive_accept_duty>\n"
                      r"(?:[^\n]*\n){0,8}[^\n]*\bbeqz(?:\.n)?\s+a10,", write),
            "device interlock not called or result ignored")
    # Pinned GCC 15 emits a binary64 compare with both zero words followed
    # by conversion of the compiler helper's equality result to bool.
    body = re.findall(r"^[0-9a-f]+:\s+[0-9a-f]+\s+(\S+)[ \t]*(.*)$",
                      policy, re.M)
    sequence = [(op, args.strip()) for op, args in body]
    require(len(sequence) == 10 and sequence[:5] == [
        ("entry", "a1, 32"), ("mov.n", "a10, a2"), ("mov.n", "a11, a3"),
        ("movi.n", "a12, 0"), ("movi.n", "a13, 0")]
        and sequence[5][0] == "l32r" and sequence[5][1].startswith("a8, ")
        and "<__eqdf2>" in sequence[5][1] and sequence[6:] == [
            ("callx8", "a8"), ("nsau", "a2, a10"), ("srli", "a2, a2, 5"),
            ("retw.n", "")], "unreviewed device duty policy")


def drive_code(elf):
    # The generic Xtensa disassembler interprets S3's saltu as excw.
    return tuple(run("xtensa-esp32s3-elf-objdump", "--disassemble=" + name, elf)
                 for name in ("fb_drive_commit", "fb_drive_commit_valid"))


def serial_interlock(commit, permit):
    # The S3 build delegates zero to the existing zero-only path. Nonzero
    # output needs a fresh clock read, the permit result and an epoch check.
    # GCC branches to the same reject block for bad duty and invalid permit.
    prefix, _, tail = commit.partition("<fb_drive_commit_valid>")
    guard = re.match(r"\n[^\n]*\bbeqz(?:\.n)?\s+a10, (\w+) ", tail)
    require(guard and re.search(r"\bcall8\s+\w+ $", prefix)
            and re.search(r"\bbgei\s+a10, 1, " + guard[1] + " ", prefix)
            and re.search(r"\bcall8\s+\w+ <fb_drive_write>", prefix)
            and "<esp_timer_get_time>" in prefix
            and "<apply>" not in prefix, "missing or unused output permit")
    epoch, _, applied = tail.partition("<apply>")
    require("<s_epoch_active>" in epoch and "<s_epoch>" in epoch
            and "<all_low>" in epoch and "<all_low>" in applied
            and "<esp_timer_get_time>" in applied,
            "missing epoch, shutdown or clock check")

    # Pin the reviewed GCC 15 instruction sequence, omitting only relocations.
    # a2:a3 is the epoch, a4:a5 the deadline, a6:a7 the signed clock.
    body = re.findall(r"^[0-9a-f]+:\s+[0-9a-f]+[ \t]+(\S+)[ \t]*(.*)$",
                      permit, re.M)
    sequence = []
    for op, args in body:
        args = re.sub(r"\w+ <fb_drive_commit_valid\+(0x\w+)>", r"\1", args)
        literal = re.fullmatch(r"a8, \w+ <[^>]+> \((\w+) <[^>]+>\)", args)
        if op == "l32r" and literal:
            args = f"a8, {int(literal[1], 16)}"
        sequence.append((op, args))
    require(sequence == [
        ("entry", "a1, 32"), ("or", "a2, a2, a3"), ("srai", "a9, a7, 31"),
        ("movi.n", "a8, 1"), ("addi.n", "a9, a9, 1"),
        ("moveqz", "a8, a2, a2"), ("and", "a8, a8, a9"), ("movi.n", "a9, 1"),
        ("bltu", "a7, a5, 0x20"), ("bne", "a5, a7, 0x1e"),
        ("bltu", "a6, a4, 0x20"), ("movi.n", "a9, 0"),
        ("and", "a2, a8, a9"), ("bnone", "a8, a9, 0x3f"),
        ("saltu", "a8, a4, a6"), ("sub", "a5, a5, a7"),
        ("sub", "a4, a4, a6"), ("movi.n", "a2, 1"),
        ("bne", "a5, a8, 0x3a"), ("l32r", "a8, 250000"),
        ("bgeu", "a8, a4, 0x3c"), ("movi.n", "a2, 0"),
        ("extui", "a2, a2, 0, 8"), ("retw.n", "")],
        "unreviewed epoch or deadline policy")


def link(elf, link_map, settings):
    symbols = {line.split()[-1] for line in run(
        "xtensa-esp-elf-nm", "--defined-only", elf).splitlines() if line}
    write, policy = (run("xtensa-esp-elf-objdump", "--disassemble=" + name, elf)
                     for name in ("fb_drive_write", "fb_drive_accept_duty"))
    interlock(symbols, write, policy)
    serial_interlock(*drive_code(elf))
    return verify_path(elf, link_map, settings)
