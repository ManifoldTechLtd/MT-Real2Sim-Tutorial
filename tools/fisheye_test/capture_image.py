#!/usr/bin/env python3
"""连接 Isaac TCP 桥, 被动接收并保存 N 帧相机 JPEG (鱼眼隔离测试取证)。

用法: python3 tools/fisheye_test/capture_image.py --port 9091 --frames 3 --out /tmp/fisheye_test
"""
import argparse
import os
import socket
import sys
import time

import msgpack

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "r2s2r", "bridge"))
from protocol import MSG_IMAGE, HEADER_SIZE, decode_header  # noqa: E402


def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("connection closed")
        buf += chunk
    return buf


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9091)
    ap.add_argument("--frames", type=int, default=3)
    ap.add_argument("--out", default="/tmp/fisheye_test")
    ap.add_argument("--timeout", type=float, default=180)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    s = socket.create_connection((args.host, args.port), timeout=args.timeout)
    s.settimeout(args.timeout)
    saved = 0
    t0 = time.time()
    while saved < args.frames and time.time() - t0 < args.timeout:
        hdr = recv_exact(s, HEADER_SIZE)
        decoded = decode_header(hdr)
        if decoded is None:
            raise ValueError("bad header magic")
        _, mtype, plen = decoded
        payload = recv_exact(s, plen)
        if mtype != MSG_IMAGE:
            continue
        msg = msgpack.unpackb(payload, raw=False)
        path = os.path.join(args.out, f"frame_{saved:02d}_{msg.get('frame_id', 'cam')}.jpg")
        with open(path, "wb") as f:
            f.write(msg["data"])
        print(f"saved {path} {msg['width']}x{msg['height']} "
              f"ts={msg['ts']:.3f} intrinsics={msg.get('intrinsics')}", flush=True)
        saved += 1
    s.close()
    if saved < args.frames:
        print(f"timeout: only {saved}/{args.frames} frames", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()