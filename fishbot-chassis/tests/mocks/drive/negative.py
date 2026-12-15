"""Check the drive oracles against safety and PWM regressions."""

import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
COMPONENTS = HERE.parents[2] / "components"
DRIVE = COMPONENTS / "drive"


def reject(test, source, original, replacement, expected):
    cc, generated, shims = sys.argv[1:]
    text = (DRIVE / source).read_text(encoding="utf-8")
    if text.count(original) != 1:
        raise RuntimeError(f"review mutation site in {source}")
    with tempfile.TemporaryDirectory(dir=Path.cwd()) as tmp:
        variant = Path(tmp) / source
        variant.write_text(text.replace(original, replacement),
                           encoding="utf-8")
        sources = [variant, HERE / f"{test}.c", HERE / "mock_idf.c",
                   COMPONENTS / "board/board.c"]
        if source == "observe.c":
            sources.append(DRIVE / "drive.c")
        includes = [HERE, generated, shims, DRIVE, DRIVE / "include",
                    COMPONENTS / "board/include", COMPONENTS / "common/include"]
        binary = Path(tmp) / "mutant"
        subprocess.run(
            [cc, "-std=c99", "-UNDEBUG", "-Wall", "-Wextra", "-Werror",
             *(f"-I{path}" for path in includes),
             *sources, "-lm", "-o", binary],
            check=True, timeout=15,
        )
        result = subprocess.run([binary], cwd=tmp, capture_output=True,
                                text=True, timeout=5)
        if (result.returncode == 0 or f"{test}.c" not in result.stderr
                or expected not in result.stderr):
            raise RuntimeError(f"missing oracle for {source}: {result}")
        print(f"{test} rejected {source} mutation at {expected}")


if __name__ == "__main__":
    reject("mock_observe", "observe.c", "return duty == 0.0;",
           "return duty <= 1.0;", "!fb_drive_write(NULL, i, rejected[j])")
    reject("mock_drive", "drive.c", "failed |= 1u << i;",
           "failed |= 1u << i; break;",
           "fb_mock.force_calls == 8")
    reject("mock_drive", "drive.c", "fabs(duty) * FB_DUTY_TICKS",
           "fabs(duty) * 499", "fb_mock.ticks[i] == 75")
    reject("mock_drive", "drive.c", "esp_rom_delay_us(2000000u / FB_PWM_HZ);",
           "(void)0;", "fb_mock.now - before_close == 4000")
    reject("mock_off_events", "drive.c", "failed |= 1u << i;",
           "failed = 1u << i;", "event.mask == mask")
    reject("mock_off_events", "drive.c", "if (!failed)\n                first",
           "if (error != ESP_OK)\n                first", "event.error == error")
    reject("mock_off_events", "drive.c", "(failed || *retry)",
           "(failed && !*retry)", "s_read < s_count")
