"""Loopback-only station. Same-origin browser requests, no file upload."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import time
from urllib.parse import urlsplit

from ..telemetry.archive import line


ASSETS = {
    "/": ("index.html", "text/html"),
    "/index.html": ("index.html", "text/html"),
    "/station.js": ("station.js", "text/javascript"),
    "/position.js": ("position.js", "text/javascript"),
    "/station.css": ("station.css", "text/css"),
}
ACTIONS = {
    "/api/connect": ("connect", {"port"}),
    "/api/disconnect": ("disconnect", set()),
    "/api/drive": ("drive", {"vx", "vy", "wz", "drive_epoch"}),
    "/api/stop": ("stop", set()),
    "/api/recover": ("recover", {"drive_epoch", "boot_id"}),
    "/api/record": ("record", {"enabled"}),
}


def _unique(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError("参数重复")
    return result


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2)

    def log_message(self, *args):
        pass

    def _valid(self, post=False):
        host = f"127.0.0.1:{self.server.server_port}"
        origins = self.headers.get_all("Origin", [])
        return (self.client_address[0] == "127.0.0.1"
                and self.headers.get_all("Host") == [host]
                and self.headers.get("Sec-Fetch-Site", "none")
                in ("none", "same-origin")
                and ((not post and not origins)
                     or origins == ["http://" + host])
                and (not post or (
                    self.headers.get_all("X-FishBot") == ["1"]
                    and self.headers.get_content_type() == "application/json")))

    def _headers(self, status, content_type, length, export=False):
        self.send_response(status)
        self.send_header("Content-Type", content_type + "; charset=utf-8")
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; object-src 'none'; "
                         "img-src 'self' data:; "
                         "style-src 'self' 'unsafe-inline'; "
                         "frame-ancestors 'none'; base-uri 'none'")
        if export:
            self.send_header("Content-Disposition",
                             'attachment; filename="records.jsonl"')
        self.end_headers()

    def _json(self, data, status=200):
        body = line(data)
        self._headers(status, "application/json", len(body))
        self.wfile.write(body)

    def _error(self, status, reason):
        self._json(dict(ok=False, error=str(reason)), status)

    def do_GET(self):
        if not self._valid():
            return self._error(403, "仅允许本机同源访问")
        path = urlsplit(self.path).path
        if path == "/api/state":
            try:
                state = self.server.link.state()
            except OSError as exc:
                return self._error(503, exc)
            return self._json(state)
        if path == "/api/export":
            try:
                stream, remaining = self.server.link.export()
            except FileNotFoundError as exc:
                return self._error(404, exc)
            with stream:
                self._headers(200, "application/x-ndjson", remaining, True)
                while remaining:
                    block = stream.read(min(remaining, 65536))
                    if not block:
                        break
                    self.wfile.write(block)
                    remaining -= len(block)
            return
        asset = ASSETS.get(path)
        if not asset:
            return self._error(404, "资源不存在")
        body = Path(__file__).with_name(asset[0]).read_bytes()
        self._headers(200, asset[1], len(body))
        self.wfile.write(body)

    def do_POST(self):
        received = time.monotonic()
        if not self._valid(post=True):
            return self._error(403, "拒绝非同源请求或不受支持的请求头")
        action = ACTIONS.get(self.path)
        if not action:
            return self._error(404, "未知请求")
        try:
            lengths = self.headers.get_all("Content-Length", [])
            if (len(lengths) != 1 or self.headers.get("Transfer-Encoding")
                    or not lengths[0].isdecimal()
                    or not 1 <= int(lengths[0]) <= 1024):
                raise ValueError("请求长度无效")
            body = self.rfile.read(int(lengths[0]))
            if len(body) != int(lengths[0]):
                raise ValueError("请求体不完整")
            data = json.loads(body.decode("utf-8"), object_pairs_hook=_unique)
            method, keys = action
            if not isinstance(data, dict) or data.keys() != keys:
                raise ValueError("请求参数不匹配")
            if method == "drive":
                data["received"] = received
            getattr(self.server.link, method)(**data)
        except (ValueError, RecursionError) as exc:
            return self._error(400, exc)
        except OSError as exc:
            return self._error(503, exc)
        self._json(dict(ok=True))


class Server(ThreadingHTTPServer):
    def __init__(self, link, port=8765):
        super().__init__(("127.0.0.1", port), Handler)
        self.link = link

    def server_close(self):
        try:
            if hasattr(self, "link"):
                self.link.disconnect(closing=True)
        finally:
            super().server_close()
