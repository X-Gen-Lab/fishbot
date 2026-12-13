"""Local style, include graph, C/C++ header and domain analyzer checks."""
from collections import Counter
import os
from pathlib import Path
import re
import subprocess
import tempfile

from configure import ROOT, read_inputs, validate
import naming

GRAPH = {
    "common": set(),
    "board": {"common"},
    "drive": {"common", "board"},
    "sensing": {"common", "board"},
    "motion": {"common"},
    "control": {"common", "motion"},
    "panel": {"common", "board"},
    "chassis": {"common", "board", "drive", "sensing", "motion", "control", "panel"},
    "main": {"chassis"},
}
STD = {"stdint.h", "stdbool.h", "stddef.h", "string.h", "math.h", "float.h",
       "limits.h", "inttypes.h", "assert.h", "stdlib.h"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def run(*args, text=None):
    subprocess.run(args, check=True, cwd=ROOT, text=True, input=text)


def sources(folder):
    return sorted(p for p in folder.rglob("*") if p.is_file() and
                  p.suffix in (".c", ".h", ".cpp"))


def graph():
    base = ROOT / "components"
    dirs = {d.name: d for d in base.iterdir() if d.is_dir()}
    dirs["main"] = ROOT / "main"
    require(dirs.keys() == GRAPH.keys(), list(dirs))
    names = Counter()
    headers = {}
    for owner, folder in dirs.items():
        for path in (folder / "include").glob("fishbot/*.h"):
            require(path.name not in headers, path)
            headers[path.name] = owner
    require(len(headers) >= 9, headers)
    includes = [f"-I{p}/include" for k, p in dirs.items() if k != "main"]
    flags = ["-pedantic", "-Wall", "-Wextra", "-Werror", *includes]
    for name, owner in headers.items():
        path = dirs[owner] / "include/fishbot" / name
        body = path.read_text(encoding="utf-8")
        require('#ifndef FISHBOT_' in body and 'extern "C"' in body and
                "\\brief" in body, path)
        for cc, lang, version in (("CC", "c", "c99"), ("CXX", "c++", "c++17")):
            run(os.getenv(cc, "gcc" if lang == "c" else "g++"), *flags,
                "-std=" + version, "-fsyntax-only", "-x", lang, "-",
                text=f'#include "fishbot/{name}"\n' * 2)
    with tempfile.TemporaryDirectory() as temp:
        for owner, folder in dirs.items():
            files = sources(folder)
            require(files and (folder / "CMakeLists.txt").exists(), owner)
            for path in files:
                body = path.read_text(encoding="utf-8")
                names.update(naming.check(path, body))
                pure = owner in ("common", "motion", "control")
                require(not re.search(r"\b(?:xp_|xplat|nexus|FISHBOT_ROS|TODO|FIXME)",
                                      body, re.I), path)
                require(re.fullmatch(r"[a-z][a-z0-9_]*\.[ch]", path.name), path)
                for inc in re.findall(r'^#\s*include\s*[<"]([^">]+)', body, re.M):
                    require(".." not in inc and not inc.startswith("/"), inc)
                    if inc == "fishbot/board_config.h":
                        require(owner in ("board", "drive", "sensing", "panel"), path)
                    elif inc.startswith("fishbot/"):
                        target = headers[inc.split("/")[1]]
                        require(target == owner or target in GRAPH[owner],
                                f"{path}: forbidden edge to {inc}")
                    elif pure or "include" in path.parts:
                        require(inc in STD, f"{path}: non-domain header {inc}")
                if path.suffix == ".c" and (pure or path.name in
                                            {"sensing.c", "panel.c", "render.c"}):
                    run("gcc", *flags, "-std=c99", "-fanalyzer", "-c", path,
                        "-o", Path(temp) / (path.stem + ".o"))
                if pure or path.name in ("control_loop.c", "mailbox.c"):
                    require(not re.search(r"\b(malloc|calloc|realloc|free|printf|"
                                          r"ESP_LOG\w*|vTaskDelayUntil)\s*\(", body),
                            f"unbounded control path: {path}")
    negatives = naming.negative_cases(ROOT / "fixture.c")
    print(f"PASS product declarations {dict(names)}, {negatives} rejected naming errors")
    print(f"PASS eight components, {len(headers)} C99 and C++17 headers, GCC analyzer")


def main():
    validate(read_inputs())
    groups = [ROOT / k for k in ("components", "main", "tests")]
    code = sum((sources(folder) for folder in groups), [])
    cmake = [ROOT / "CMakeLists.txt", ROOT / "tools/configure.cmake"]
    for folder in groups:
        cmake.extend(folder.rglob("CMakeLists.txt"))
    for path in code + cmake:
        raw = path.read_bytes()
        require(b"\r" not in raw and raw.endswith(b"\n") and b"\t" not in raw, path)
        for i, line in enumerate(raw.decode("utf-8").splitlines(), 1):
            require(len(line) <= 80, f"{path}:{i}: line exceeds 80 columns")
    run("clang-format", "--dry-run", "--Werror", *code)
    # gersemi leaves unknown ESP-IDF commands intact. The target verification
    # checks their resolved graph and actual compilation units separately.
    run("gersemi", "--check", *cmake)
    print(f"PASS formatting {len(code)} C/C++ and {len(cmake)} CMake files")
    graph()


if __name__ == "__main__":
    main()
