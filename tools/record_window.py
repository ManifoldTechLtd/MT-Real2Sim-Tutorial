#!/usr/bin/env python3
"""通过 X11 直接抓取 Isaac 窗口内容并编码为 mp4 (不受窗口遮挡/焦点影响)。

不依赖 numpy: X11 ZPixmap 为 32-bit BGRX, 直接以 ffmpeg rawvideo bgr0 写入。
只依赖 python-xlib (纯 Python); 若当前解释器找不到, 自动从仓库 .pydeps-scene/
追加搜索路径 (兼容系统 Python 与 conda Python 3.13)。

用法:
  python3 tools/record_window.py --out /path/demo.mp4 [--fps 10]
  # 窗口默认自动查找 (WM_CLASS=IsaacSim); 也可 --window 0x9000005 指定
停止: Ctrl+C, 或创建 --stop-file 指定的文件。视口是什么录什么 (切 camera1 即跟随视角)。
"""
import argparse
import os
import select
import signal
import subprocess
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

try:
    from Xlib import X, display
except ModuleNotFoundError:
    sys.path.append(os.path.join(REPO, ".pydeps-scene"))
    from Xlib import X, display


def find_isaac_window(d):
    root = d.screen().root
    found = []

    def walk(win):
        if found:
            return
        try:
            cls = win.get_wm_class()
        except Exception:
            cls = None
        if cls and cls[0] == "IsaacSim":
            found.append(win)
            return
        try:
            children = win.query_tree().children
        except Exception:
            children = []
        for c in children:
            walk(c)

    walk(root)
    if found:
        return found[0]
    for w in root.query_tree().children:
        try:
            name = w.get_wm_name() or ""
        except Exception:
            continue
        if "Isaac Sim" in name:
            return w
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--display", default=os.environ.get("DISPLAY", ":1"))
    ap.add_argument("--window", default="")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--crf", type=int, default=15)
    ap.add_argument("--preset", default="fast")
    ap.add_argument("--crop", default="full", help="full, viewport, or x,y,w,h")
    ap.add_argument("--stop-file", default="")
    args = ap.parse_args()

    stop = {"flag": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(flag=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(flag=True))

    d = display.Display(args.display)
    if args.window:
        win = d.create_resource_object("window", int(args.window, 0))
    else:
        win = find_isaac_window(d)
        if win is None:
            raise SystemExit("未找到 Isaac 窗口 (WM_CLASS=IsaacSim); 用 --window 指定")
    g = win.get_geometry()
    w, h = g.width, g.height
    print(f"[rec] window 0x{win.id:08x} {w}x{h} -> {args.out} @ {args.fps}fps", flush=True)

    crop_mode = str(args.crop or "full").strip().lower()
    crop_filters = []
    if crop_mode == "viewport":
        # Isaac Sim 6.2 default layout measured on the 1440x900 client window:
        # viewport render interior starts near (50,60), ends before the right Stage panel
        # at x=1000 and before the viewport footer at y=584.
        vx = max(0, int(round(w * 50 / 1440)))
        vy = max(0, int(round(h * 60 / 900)))
        vw = min(w - vx, int(round(w * 950 / 1440)))
        vh = min(h - vy, int(round(h * 524 / 900)))
        vw -= vw % 2
        vh -= vh % 2
        crop_filters.append(f"crop={vw}:{vh}:{vx}:{vy}")
        print(f"[rec] viewport crop x={vx} y={vy} w={vw} h={vh}", flush=True)
    elif crop_mode not in ("", "full", "none"):
        try:
            cx, cy, cw, ch = [int(float(v)) for v in crop_mode.split(",")]
        except Exception:
            raise SystemExit("--crop 必须是 full、viewport 或 x,y,w,h")
        if cw <= 0 or ch <= 0 or cx < 0 or cy < 0 or cx + cw > w or cy + ch > h:
            raise SystemExit(f"--crop 超出窗口范围: {crop_mode} (window {w}x{h})")
        cw -= cw % 2
        ch -= ch % 2
        crop_filters.append(f"crop={cw}:{ch}:{cx}:{cy}")
    crop_filters.append("crop=trunc(iw/2)*2:trunc(ih/2)*2")
    vf = ",".join(crop_filters)

    proc = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo",
         "-pix_fmt", "bgr0", "-s", f"{w}x{h}", "-r", str(args.fps), "-use_wallclock_as_timestamps", "1", "-i", "-",
         "-vf", vf,
         "-vsync", "cfr", "-r", str(args.fps),
         "-c:v", "libx264", "-preset", str(args.preset), "-crf", str(args.crf),
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.out],
        stdin=subprocess.PIPE)

    dt = 1.0 / args.fps
    frames = 0
    t0 = time.time()
    use_stdin = sys.stdin is not None and sys.stdin.isatty()
    try:
        while not stop["flag"] and not (args.stop_file and os.path.exists(args.stop_file)):
            if use_stdin and select.select([sys.stdin], [], [], 0)[0]:
                if not sys.stdin.read(1):
                    use_stdin = False
                    continue
                break
            t = time.time()
            img = win.get_image(0, 0, w, h, X.ZPixmap, 0xFFFFFFFF)
            proc.stdin.write(img.data)
            frames += 1
            # Keep output wall-clock aligned even if a capture occasionally misses its slot.
            expected = int((time.time() - t0) * args.fps) + 1
            while frames < expected:
                proc.stdin.write(img.data)
                frames += 1
            rest = dt - (time.time() - t)
            if rest > 0:
                time.sleep(rest)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        try:
            proc.stdin.close()
        except Exception:
            pass
        proc.wait()
        print(f"[rec] stopped: {frames} frames, {time.time()-t0:.1f}s -> {args.out}", flush=True)


if __name__ == "__main__":
    main()