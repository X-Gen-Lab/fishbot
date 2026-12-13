"""Check the SDK used by idf.py, including recursive dependencies."""
import hashlib
from importlib import metadata
import json
import os
import subprocess
from pathlib import Path


def require(condition, message):
    if not condition:
        raise SystemExit(f"FishBot SDK mismatch: {message}")


def versions():
    return json.loads(Path(__file__).with_name("sdk.lock.json").read_bytes())


def check_python(lock):
    data = Path(__file__).with_name("idf-python.lock").read_bytes()
    require(hashlib.sha256(data).hexdigest() == lock["idf_python_lock_sha256"],
            "idf-python.lock digest")
    changes = []
    lines = data.decode().splitlines()
    for line in lines:
        name, _, expected = line.partition("==")
        require(name and expected, f"malformed dependency: {line}")
        try:
            actual = metadata.version(name)
        except metadata.PackageNotFoundError:
            actual = "missing"
        if actual != expected:
            changes.append(f"{line} (found {actual})")
    require(not changes, f"{len(changes)} Python packages differ: " +
            ", ".join(changes))
    print(f"Verified {len(lines)} locked IDF Python packages")


def check_tool(command, expected):
    actual = subprocess.check_output([command, "--version"],
                                     text=True).splitlines()[0]
    require(actual == expected, f"{command}: expected {expected}, got {actual}")
    print(command, actual)


def check():
    lock = versions()
    check_python(lock)
    sdk = Path(os.environ["IDF_PATH"]).resolve()

    def git(*args):
        return subprocess.check_output(["git", *args], text=True, cwd=sdk)

    require(git("rev-parse", "HEAD").strip() == lock["commit"], lock["commit"])
    require(git("rev-parse", f"{lock['version']}^{{commit}}").strip() ==
            lock["commit"], lock["version"])
    modules = {}
    for line in git("submodule", "status", "--recursive").splitlines():
        require(line.startswith(" "), line)
        sha, path, *_ = line.split()
        modules[path] = sha
    require(modules == lock["submodules"], "unexpected submodule set")
    require(not git("status", "--porcelain", "--ignore-submodules=none"),
            "dirty SDK tree or submodule")
    require(hashlib.sha256((sdk / "tools/tools.json").read_bytes()).hexdigest()
            == lock["tools_json_sha256"], "tools.json")
    release = lock["xtensa-esp-elf"]
    gcc = release.removeprefix("esp-").split("_")[0]
    for command in ("xtensa-esp-elf-gcc", "xtensa-esp32s3-elf-gcc"):
        check_tool(command, f"xtensa-esp-elf-gcc (crosstool-NG {release}) {gcc}")
    print(f"Verified {lock['version']} {lock['commit']} + {len(modules)} modules")


if __name__ == "__main__":
    check()
