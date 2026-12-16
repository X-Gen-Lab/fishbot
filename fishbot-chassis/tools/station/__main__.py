"""Start the desktop station with python -B -m tools.station."""

import argparse
import json
from pathlib import Path
import webbrowser

from .link import Link
from .server import Server


def imu_profile(path):
    """Only send the binding and the provisional calibration to the UI."""
    if path.stat().st_size > 262144:
        raise ValueError("IMU 候选文件超过 256 KiB")
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or data.get("status") != "candidate" or (
            data.get("commissioned") is not False or
            data.get("mode") not in ("static", "six") or
            not isinstance(data.get("identity"), dict) or
            not isinstance(data.get("candidate"), dict)):
        raise ValueError("无效的 IMU 候选文件")
    profile = {key: data[key] for key in (
        "status", "commissioned", "mode", "identity", "candidate")}
    json.dumps(profile, allow_nan=False)
    return profile


def main(argv=None):
    parser = argparse.ArgumentParser(description="FishBot 本机串口工作台")
    parser.add_argument("--port", type=int, default=8765,
                        help="本机 HTTP 端口，0 为系统分配")
    parser.add_argument("--out", type=Path,
                        default=Path.home() / "FishBot" / "station",
                        help="仓库以外的录制目录")
    parser.add_argument("--no-browser", action="store_true",
                        help="不自动打开浏览器")
    parser.add_argument("--imu-profile", type=Path,
                        help="只用于本机定位对照的 IMU 候选 JSON")
    args = parser.parse_args(argv)
    if not 0 <= args.port <= 65535:
        parser.error("端口必须位于 0–65535")
    try:
        profile = imu_profile(args.imu_profile) if args.imu_profile else None
        with Server(Link(args.out, profile), args.port) as app:
            url = f"http://127.0.0.1:{app.server_port}/"
            print(f"FishBot {url}", flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            app.serve_forever()
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
