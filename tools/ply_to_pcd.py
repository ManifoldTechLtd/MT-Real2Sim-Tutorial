#!/usr/bin/env python3
"""PLY → PCD 转换 (供 build_scan_scene.py / build_color_lut.py 使用)。

两种模式:
  --mode xyz        普通点云 (x/y/z), 二进制流式转换, 支持 --stride 降采样。
                    用于导航地图占用栅格 (只读 xyz)。
  --mode gsplat-rgb 3DGS PLY: 从 f_dc_0..2 (SH DC 项) 还原 RGB,
                    c = 0.5 + SH_C0·f_dc; 支持 --opacity-min 过滤低不透明度高斯。
                    用于点云颜色表 (build_color_lut.py 需要 rgb 字段)。

输出始终为 PCD binary, rgb 以 packed float 存储 (与 PCL/iter_pcd 约定一致)。

用法:
  python tools/ply_to_pcd.py --input cloud.ply --output cloud.pcd --mode xyz --stride 2
  python tools/ply_to_pcd.py --input 3dgs.ply --output 3dgs_rgb.pcd --mode gsplat-rgb
"""
import argparse
import struct

import numpy as np

SH_C0 = 0.28209479177387814


def _read_pcd_header(f):
    fields, sizes, types, counts = [], [], [], []
    n = None
    while True:
        line = f.readline()
        if not line:
            raise ValueError("unexpected EOF before end_header")
        s = line.decode("ascii", "ignore").strip()
        if s.startswith("end_header"):
            break
        if not s or s.startswith("comment") or s.startswith("obj_info"):
            continue
        key, _, rest = s.partition(" ")
        vals = rest.split()
        if key == "format":
            fmt = vals[0]
        elif key == "element" and vals[0] == "vertex":
            n = int(vals[1])
        elif key == "property" and vals[0] == "float":
            fields.append(vals[1])
            sizes.append(4)
            types.append("F")
            counts.append(1)
    if n is None:
        raise ValueError("no vertex element")
    return fmt, fields, n


def convert_xyz(inp, out, stride):
    with open(inp, "rb") as f:
        fmt, fields, n = _read_pcd_header(f)
        if fmt != "binary_little_endian":
            raise SystemExit(f"mode xyz 仅支持 binary_little_endian, got {fmt}")
        if not all(k in fields for k in ("x", "y", "z")):
            raise SystemExit("缺少 x/y/z 属性")
        rec = np.dtype([(name, "<f4") for name in fields])
        offset = {name: rec.fields[name][1] for name in fields}
        total = 0
        written = 0
        with open(out, "wb") as g:
            g.write(b"# .PCD v0.7 - Point Cloud Data file format\n"
                    b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                    b"COUNT 1 1 1\n")
            # WIDTH/HEIGHT/POINTS 先占位, 最后回填
            width_pos = g.tell()
            g.write(b"WIDTH 0000000000\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n")
            points_pos = g.tell()
            g.write(b"POINTS 0000000000\nDATA binary\n")
            data_start = g.tell()
            while True:
                a = np.fromfile(f, dtype=rec, count=2_000_000)
                if a.size == 0:
                    break
                total += a.size
                a = a[::stride]
                xyz = np.stack([a[n].astype(np.float32) for n in ("x", "y", "z")], 1)
                ok = np.isfinite(xyz).all(1)
                xyz = xyz[ok]
                g.write(xyz.tobytes())
                written += len(xyz)
            assert total == n, f"read {total} != header {n}"
            g.seek(width_pos)
            g.write(f"WIDTH {written:010d}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n".encode())
            g.seek(points_pos)
            g.write(f"POINTS {written:010d}\nDATA binary\n".encode())
    print(f"[ply_to_pcd] {inp} -> {out}: {written}/{total} points (stride {stride})")


def convert_gsplat_rgb(inp, out, opacity_min):
    from plyfile import PlyData
    ply = PlyData.read(inp)
    v = ply["vertex"]
    names = [p.name for p in v.properties]
    for k in ("x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2"):
        if k not in names:
            raise SystemExit(f"缺少属性 {k}")
    xyz = np.stack([v["x"], v["y"], v["z"]], 1).astype(np.float32)
    dc = np.stack([v["f_dc_0"], v["f_dc_1"], v["f_dc_2"]], 1).astype(np.float32)
    rgb = np.clip(0.5 + SH_C0 * dc, 0.0, 1.0)
    keep = np.isfinite(xyz).all(1)
    if "opacity" in names and opacity_min > 0.0:
        alpha = 1.0 / (1.0 + np.exp(-np.asarray(v["opacity"], dtype=np.float32)))
        keep &= alpha >= opacity_min
    xyz, rgb = xyz[keep], rgb[keep]
    packed = (np.round(rgb * 255).astype(np.uint32))
    packed = (packed[:, 0] << 16) | (packed[:, 1] << 8) | packed[:, 2]
    rec = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
    buf = np.empty(len(xyz), dtype=rec)
    buf["x"], buf["y"], buf["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    buf["rgb"] = packed.view(np.float32)
    with open(out, "wb") as g:
        g.write(f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\n"
                f"TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(buf)}\nHEIGHT 1\n"
                f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(buf)}\nDATA binary\n".encode())
        g.write(buf.tobytes())
    print(f"[ply_to_pcd] {inp} -> {out}: {len(buf)} gaussians with rgb "
          f"(opacity_min={opacity_min})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--mode", choices=["xyz", "gsplat-rgb"], default="xyz")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--opacity-min", type=float, default=0.0)
    args = ap.parse_args()
    if args.mode == "xyz":
        convert_xyz(args.input, args.output, max(1, args.stride))
    else:
        convert_gsplat_rgb(args.input, args.output, args.opacity_min)


if __name__ == "__main__":
    main()