#!/usr/bin/env python3
"""Zero-dependency local server for the MT-Real2Sim project page.

Serves the repository as document root and the two whitelisted English demo
videos under /local_videos/ with HTTP Range support.
"""

from __future__ import annotations

import argparse
import os
import re
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
VIDEO_WHITELIST = {
    "rua_isaac_en_20261219_154156.mp4",
    "rua_webui_en_20261219_154156.mp4",
}
RANGE_RE = re.compile(r"bytes=(\d*)-(\d*)$")


class ProjectPageHandler(SimpleHTTPRequestHandler):
    video_dir = Path(os.environ.get("PROJECT_PAGE_VIDEO_DIR", str(Path.home() / "Videos")))

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(REPO), **kwargs)

    def log_message(self, fmt, *args):
        print("%s - %s" % (self.address_string(), fmt % args), flush=True)

    def _redirect_root(self) -> bool:
        if self.path in ("/", "/project_page", "/project_page/"):
            self.send_response(302)
            self.send_header("Location", "/project_page/index.html")
            self.send_header("Content-Length", "0")
            self.end_headers()
            return True
        return False

    def _video_path(self) -> Path | None:
        prefix = "/local_videos/"
        if not self.path.startswith(prefix):
            return None
        name = self.path[len(prefix):].split("?", 1)[0]
        if name not in VIDEO_WHITELIST:
            return Path("__not_whitelisted__")
        root = self.video_dir.resolve()
        path = (root / name).resolve()
        if path.parent != root or not path.is_file():
            return Path("__missing__")
        return path

    def _serve_video(self, head_only=False) -> None:
        path = self._video_path()
        if path is None:
            self.send_error(404)
            return
        if str(path) == "__not_whitelisted__":
            self.send_error(403, "only the two English RUA demo videos are served")
            return
        if str(path) == "__missing__":
            self.send_error(404, "video file not found")
            return

        size = path.stat().st_size
        start, end = 0, size - 1
        partial = False
        range_header = self.headers.get("Range")
        if range_header:
            match = RANGE_RE.match(range_header.strip())
            if not match:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return
            first, last = match.groups()
            try:
                if first:
                    start = int(first)
                    end = int(last) if last else size - 1
                elif last:
                    length = int(last)
                    start = max(0, size - length)
                else:
                    raise ValueError
                if start >= size or end < start:
                    raise ValueError
                end = min(end, size - 1)
                partial = True
            except ValueError:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return

        length = end - start + 1
        self.send_response(206 if partial else 200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", "no-store")
        if partial:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        if head_only:
            return
        with path.open("rb") as f:
            f.seek(start)
            remaining = length
            while remaining > 0:
                chunk = f.read(min(1024 * 1024, remaining))
                if not chunk:
                    break
                try:
                    self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError):
                    break
                remaining -= len(chunk)

    def do_GET(self):
        if self._redirect_root():
            return
        if self.path.startswith("/local_videos/"):
            self._serve_video(False)
            return
        super().do_GET()

    def do_HEAD(self):
        if self._redirect_root():
            return
        if self.path.startswith("/local_videos/"):
            self._serve_video(True)
            return
        super().do_HEAD()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8780)
    parser.add_argument("--video-dir", default=os.environ.get("PROJECT_PAGE_VIDEO_DIR", str(Path.home() / "Videos")))
    args = parser.parse_args()
    ProjectPageHandler.video_dir = Path(args.video_dir)
    server = ThreadingHTTPServer((args.host, args.port), ProjectPageHandler)
    url = f"http://{args.host}:{args.port}/project_page/index.html"
    print(f"Serving MT-Real2Sim project page at {url}", flush=True)
    print(f"Video directory: {ProjectPageHandler.video_dir}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
