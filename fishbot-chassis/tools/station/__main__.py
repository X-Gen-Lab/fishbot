"""Start the desktop station with python -B -m tools.station."""

import argparse
from pathlib import Path
import webbrowser

from .link import Link
from .server import Server


def main(argv=None):
    parser = argparse.ArgumentParser(description="FishBot 本机串口工作台")
    parser.add_argument("--port", type=int, default=8765,
                        help="本机 HTTP 端口，0 为系统分配")
    parser.add_argument("--out", type=Path,
                        default=Path.home() / "FishBot" / "station",
                        help="仓库以外的录制目录")
    parser.add_argument("--no-browser", action="store_true",
                        help="不自动打开浏览器")
    args = parser.parse_args(argv)
    if not 0 <= args.port <= 65535:
        parser.error("端口必须位于 0–65535")
    try:
        with Server(Link(args.out), args.port) as app:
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
