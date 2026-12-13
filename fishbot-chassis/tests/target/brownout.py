"""Check the linked ESP32-S3 RTC interrupt path in the locked SDK build."""
from collections import Counter
import re
import subprocess

def require(condition, message):
    if not condition:
        raise ValueError(message)


ISR = "rtc_brownout_isr_handler"
HINT = "esp_reset_reason_set_hint"
IRAM = ".iram0.text"


def verify_path(elf, link_map, config):
    def dump(*args):
        return subprocess.check_output(["xtensa-esp-elf-objdump", *args, elf], text=True)

    needed = {"CONFIG_ESP_BROWNOUT_DET=y", "CONFIG_ESP_BROWNOUT_USE_INTR=y",
              "CONFIG_ESP_SYSTEM_BROWNOUT_INTR=y", "CONFIG_SPI_FLASH_BROWNOUT_RESET=y"}
    require(needed <= set(config.read_text().splitlines()), "wrong brownout configuration")
    sections = {name: (int(addr, 16), int(size, 16), int(offset, 16))
                for name, size, addr, offset in re.findall(
                    r"^\s*\d+ (\.\S+)\s+(\w+)\s+(\w+)\s+\w+\s+(\w+)", dump("-h"), re.M)}
    symbols, functions = {}, {}
    for line in dump("-t").splitlines():
        fields = line.split()
        if len(fields) >= 5 and re.fullmatch("[0-9a-f]+", fields[-2]) and re.fullmatch("[0-9a-f]{8}", fields[0]):
            pc, section, size, name = int(fields[0], 16), fields[-3], int(fields[-2], 16), fields[-1]
            symbols[name] = pc, section, size, fields[1]
            if "F" in fields and size:
                functions[pc] = name
    hint, section, _, binding = symbols[HINT]
    require(binding == "g" and section == IRAM and re.search(
        rf"\.text\.{HINT}\s+0x{hint:x}\s+0x\w+\s+\S*libesp_system\.a\(reset_reason\.c\.obj\)",
        link_map), "reset hint is not the strong SDK IRAM definition")
    for name in ("s_rtc_isr_handler_list", "s_rtc_isr_handler_list_lock",
                 "s_brownout_callback", "flash_brownout_needs_reset"):
        require(symbols[name][1] in (".dram0.data", ".dram0.bss"), f"external data: {name}")
    require(symbols["s_brownout_callback"][1] == ".dram0.bss" and
            not any("brownout" in k and "register" in k for k in symbols),
            "unreviewed brownout callback")
    body = elf.read_bytes()

    def literal(addr, area):
        start, size, offset = sections[area]
        require(start <= addr <= start + size - 4, "literal pool outside " + area)
        pos = offset + addr - start
        return int.from_bytes(body[pos:pos+4], "little")

    def instructions(name):
        # Decode again at branch targets that linear objdump missed after
        # Xtensa alignment bytes. Never interpret padding after j as code.
        start, _, size, _ = symbols[name]
        stop = start + size
        decoded, reached, pending = {}, {}, [start]
        while pending:
            pc = pending.pop()
            if pc in reached or pc == stop:
                continue
            require(start <= pc < stop, f"{name}: jump outside function {pc:x}")
            if pc not in decoded:
                lines = dump("-d", f"--start-address={pc}", f"--stop-address={stop}")
                for addr, code, op, args in re.findall(
                        r"^([0-9a-f]+):\s+([0-9a-f]+)[ \t]+(\S+)[ \t]*(.*)$", lines, re.M):
                    decoded[int(addr, 16)] = len(code)//2, op, args
            length, op, args = decoded[pc]
            require(length in (2, 3) and not op.startswith((".", "jx")), f"{name}: decode {pc:x}")
            reached[pc] = op, args
            if op == "j" or op.startswith(("b", "loop")):
                target = re.search(r"([0-9a-f]{8}) <", args)
                require(target, f"{name}: unknown branch {pc:x}")
                pending.append(int(target[1], 16))
            if op != "j" and not op.startswith("ret"):
                pending.append(pc + length)
        return sorted(reached.items())

    def target(args):
        return int(re.search(r"([0-9a-f]{8}) <", args)[1], 16)

    init = instructions("esp_brownout_init")
    sequence = "\n".join(f"{op} {args}" for _, (op, args) in init)
    # IDF 6.1.1 / Xtensa GCC 15 loads the mask directly into a12.
    setup = sequence.partition("<rtc_isr_register>")[0]
    require(re.search(r"movi\S* a12, 0x200", setup) and "a13, 1" in setup
            and "<rtc_isr_register>" in sequence
            and any(op == "l32r" and args.startswith("a10,") and
                    literal(target(args), ".flash.text") == symbols[ISR][0]
                    for _, (op, args) in init), "wrong RTC handler, mask or IRAM flag")
    register = dump("-d", "--disassemble=rtc_isr_register")
    require("<rtc_isr>" in register, "RTC dispatcher not registered")

    queue, seen, calls, literals = ["rtc_isr", "rtc_isr_noniram_disable", "rtc_isr_noniram_enable", ISR], set(), [], Counter()
    while queue:
        name = queue.pop()
        if name in seen:
            continue
        seen.add(name)
        require(symbols[name][1] == IRAM, f"non-IRAM handler: {name}")
        code = instructions(name)
        for i, (pc, (op, args)) in enumerate(code):
            if op == "l32r":
                value = literal(target(args), IRAM)
                literals[name] += 1
                # Constants naming the failing source site may only feed
                # the SDK's cache-aware assertion handler, never a load.
                if 0x3c000000 <= value < 0x3e000000:
                    tail = code[i+1:i+7]
                    call = next((j for j, (_, (m, _)) in enumerate(tail) if m.startswith("call")), None)
                    require(call is not None and "<__assert_func>" in tail[call][1][1]
                            and all(m.startswith(("movi", "l32r", "nop")) or
                                    (m, a) == ("or", "a1, a1, a1")
                                    for _, (m, a) in tail[:call]),
                            f"{name}: external constant {value:x} at {pc:x}")
                require(not 0x42000000 <= value < 0x44000000, f"{name}: Flash target {value:x}")
            if not op.startswith("call"):
                continue
            if op.startswith("callx"):
                previous, source = code[i-1][1]
                if name == "rtc_isr" and previous.startswith("l32i") and source == "a8, a7, 4":
                    dest = symbols[ISR][0]
                elif name == ISR and args == "a10" and previous.startswith("beqz"):
                    require(any("<s_brownout_callback>" in a for _, (_, a) in code[:i]),
                            "unknown callback slot")
                    continue
                else:
                    require(previous == "l32r" and source.startswith(args + ","),
                            f"{name}: unresolved indirect call {pc:x}")
                    dest = literal(target(source), IRAM)
            else:
                dest = target(args)
            if 0x40000000 <= dest < 0x40080000:
                callee = f"ROM:{dest:x}"
            else:
                callee = functions.get(dest)
                require(callee and symbols[callee][1] == IRAM, f"{name}: external call {dest:x}")
                # The SDK assertion is the terminal failure boundary.
                if callee != "__assert_func":
                    queue.append(callee)
            calls.append([name, f"{pc:x}", callee, f"{dest:x}"])
    require(any(src == ISR and dst == HINT for src, _, dst, _ in calls)
            and {"rtc_isr", ISR, HINT, "esp_cpu_stall", "spi_flash_brownout_need_reset",
                 "bootloader_flash_reset_chip", "bootloader_flash_execute_command_common",
                 "xPortEnterCriticalTimeout", "vPortExitCritical"} <= seen,
            "incomplete linked RTC path")
    assertion = dump("-d", "--disassemble=__assert_func")
    require("<spi_flash_cache_enabled>" in assertion and
            symbols["spi_flash_cache_enabled"][1] == IRAM, "missing cache-aware assertion")
    print("PASS RTC brownout IRAM", hex(hint), len(calls), "calls", sum(literals.values()), "literals")
    return {"hint": hex(hint), "calls": calls, "literals": dict(literals)}
