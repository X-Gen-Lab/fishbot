"""Check the SDK used by idf.py, including recursive dependencies."""
import hashlib
import json
import os
import subprocess
from pathlib import Path


def require(condition, message):
    if not condition:
        raise SystemExit(f"FishBot SDK mismatch: {message}")


def check():
    lock = json.loads(Path(__file__).with_name("sdk.lock.json").read_bytes())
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
    version = subprocess.check_output(["xtensa-esp-elf-gcc", "--version"],
                                      text=True).splitlines()[0]
    require(lock["xtensa-esp-elf"] in version, version)
    print(f"Verified {lock['version']} {lock['commit']} + {len(modules)} modules")
    print(version)


if __name__ == "__main__":
    check()
