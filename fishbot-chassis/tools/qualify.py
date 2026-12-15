"""Validate one native build. Only a clean, identified Git checkout can export."""
import argparse
from hashlib import sha256
from importlib import metadata
import json
from pathlib import Path
import platform
import re
import subprocess
import sys

import configure
import sdk

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests/target"))
from verify import APP, BOOT, TABLE, require, run
import verify


def identity(root, export):
    head = subprocess.run(["git", "rev-parse", "--verify", "HEAD"], cwd=root,
                          text=True, capture_output=True)
    if not export:
        return head.stdout.strip() if head.returncode == 0 else "unknown"
    require(root == ROOT and head.returncode == 0 and
            re.fullmatch("[0-9a-f]{40}", head.stdout.strip()),
            "export requires the matching Git checkout")
    require(not run("git", "-C", root, "status", "--porcelain"),
            "export requires a clean Git tree")
    return head.stdout.strip()


def check(build, export):
    sdk.check()
    desc = configure.decode(build / "project_description.json")
    root = Path(desc["project_path"]).resolve()
    commit = identity(root, export)
    if export:
        # Ninja must not need to recompile changed inputs or relink the app.
        require("no work to do." in run("ninja", "-C", build, "-n", APP + ".elf"),
                "stale build, run idf.py build")
    files = {}
    for name in (APP + ".bin", APP + ".elf", APP + ".map", BOOT, TABLE,
                 "bootloader/bootloader.elf", "flash_args", "flasher_args.json",
                 "config/sdkconfig.json", "compile_commands.json",
                 "project_description.json"):
        path = build / name
        require(path.resolve() == path and path.stat().st_size > 0, name)
        files[name] = path.read_bytes()
    files["sdkconfig"] = (root / "sdkconfig").read_bytes()
    for name in ("sdkconfig.defaults", "sdkconfig.defaults.esp32s3",
                 "partitions.csv", "tools/sdk.lock.json", "tools/idf-python.lock"):
        files[name] = (root / name).read_bytes()
    inputs = configure.read_inputs()
    mode = inputs["chassis"]["mode"]
    commissioned = inputs["calibration"]["commissioned"]
    require(mode == "serial" and commissioned is False,
            "unexpected product mode or calibration approval")
    profile = configure.digest(inputs)
    for name, body in configure.render(inputs, commit).items():
        data = (build / "generated" / name).read_bytes()
        require(data == body.encode(), f"generated configuration drift: {name}")
        files["generated/" + name] = data
    defaults = files["sdkconfig.defaults"] + files["sdkconfig.defaults.esp32s3"]
    verify.config(files["sdkconfig"].decode().splitlines(),
                  json.loads(files["config/sdkconfig.json"]),
                  defaults.decode().splitlines())
    sources = verify.graph(desc, root, build)
    link_map = files[APP + ".map"].decode()
    verify.units(json.loads(files["compile_commands.json"]), sources, build, link_map)
    verify.recipe(files["flash_args"].decode(), json.loads(files["flasher_args.json"]))
    verify.partitions(files[TABLE])
    verify.image(files[BOOT], boot=True)
    verify.image(files[APP + ".bin"])
    verify.application(files[APP + ".bin"], files[APP + ".elf"], commit, profile)
    verify.regenerate(build)
    brownout = verify.link(build / (APP + ".elf"), link_map, root / "sdkconfig")
    memory = run(sys.executable, "-m", "esp_idf_size", "--format", "json2",
                 build / (APP + ".map"))
    files["memory.json"] = (memory + "\n").encode()
    files["bootloader.bin"] = files[BOOT]
    files["partition-table.bin"] = files[TABLE]
    manifest = {
        "project": APP, "version": desc["project_version"], "commit": commit,
        "target": desc["target"], "mode": mode, "commissioned": commissioned,
        "config_sha256": profile, "sdkconfig_sha256": sha256(files["sdkconfig"]).hexdigest(),
        "sdk_url": "https://github.com/espressif/esp-idf.git",
        "sdk": json.loads(files["tools/sdk.lock.json"]),
        "compiler": run(desc["c_compiler"], "--version").splitlines()[0],
        "python": platform.python_version(), "platform": platform.platform(),
        "python_packages": {p.metadata["Name"]: p.version
                            for p in metadata.distributions()},
        "cmake": run("cmake", "--version").splitlines()[0],
        "ninja": run("ninja", "--version"), "brownout": brownout,
        "product_sources": sorted(str(p.relative_to(root)) for p in sources),
        "memory": json.loads(memory), "physical_shutdown": "NOT_VERIFIED",
        "artifacts": {k: {"bytes": len(v), "sha256": sha256(v).hexdigest()}
                      for k, v in files.items()},
    }
    print(f"PASS target {commit} {len(sources)} C units, "
          f"{len(files[APP + '.bin'])} bytes, profile {profile}")
    if export:
        require(identity(root, True) == commit, "source changed during verification")
    return files, manifest


def save(out, files, manifest):
    require(not out.is_relative_to(ROOT.parent), "export outside the Git checkout")
    out.mkdir(parents=True, exist_ok=False)
    files["build-manifest.json"] = (json.dumps(
        manifest, sort_keys=True, indent=2) + "\n").encode()
    sums = []
    for name, data in sorted(files.items()):
        target = out / name
        target.parent.mkdir(exist_ok=True, parents=True)
        target.write_bytes(data)
        sums.append(f"{sha256(data).hexdigest()}  {name}\n")
    (out / "SHA256SUMS").write_bytes("".join(sums).encode())
    print("Verified build artifacts:", out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, default=ROOT / "build")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="New directory outside the checkout")
    mode.add_argument("--inspect", action="store_true",
                      help="Check an experimental build, without exporting evidence")
    args = parser.parse_args()
    files, manifest = check(args.build.resolve(), not args.inspect)
    if args.out:
        save(args.out.resolve(), files, manifest)
