#!/usr/bin/env python3
"""One-click Q9000 + MindCloudX AI scene converter for MT-Real2Sim.

Converts 3dgs.ply + mesh.ply + optional cloud.pcd into a packed
<name>_gaussroot.usdz and, for navigation scenes, map + launch config.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import zipfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
NAME_RE = re.compile(r"^[a-z0-9_]{2,40}$")
REQUIREMENTS = REPO / "docs" / "mt-r2s" / "mindx2isaacsim" / "requirements.txt"
CONVERTER_MODULES = ["numpy", "plyfile", "open3d", "pxr", "msgpack", "scipy"]

SCENE_NAME_HINTS = {
    "5号楼 5f": "bldg5_5f", "5号楼 8-9f": "bldg5_8_9f",
    "大众车": "car", "凉亭": "pavilion",
}


def suggest_scene_name(title: str, index: int = 1) -> str:
    t = title.strip().lower()
    if t in SCENE_NAME_HINTS:
        return SCENE_NAME_HINTS[t]
    slug = re.sub(r"[^a-z0-9]+", "_", t).strip("_")
    if 2 <= len(slug) <= 40:
        return slug
    return f"scene_{index}"


def scan_convert_sets(raw_root: str | Path) -> dict:
    """Detect (3dgs ply, mesh ply, pcd) groups using the same flat-prefix and
    subfolder rules as webui/server.py, plus a direct single-scene folder."""
    root = Path(raw_root).expanduser().resolve()
    if not root.is_dir():
        raise ValueError(f"not a directory: {root}")
    children = list(root.iterdir())
    plies = [c for c in children if c.is_file() and c.suffix.lower() == ".ply"]
    pcds = [c for c in children if c.is_file() and c.suffix.lower() == ".pcd"]
    groups = []

    def add(title, gauss, mesh, pcd):
        groups.append({
            "title": title,
            "suggested": suggest_scene_name(title, len(groups) + 1),
            "gauss": str(gauss), "mesh": str(mesh), "pcd": str(pcd) if pcd else "",
            "sizes_mb": [round(gauss.stat().st_size / 1e6), round(mesh.stat().st_size / 1e6),
                          round(pcd.stat().st_size / 1e6) if pcd else 0],
        })

    # Flat-prefix layout: common scan prefix embedded in all three filenames.
    for pcd in pcds:
        base = pcd.stem
        lb = base.lower()
        gauss = next((p for p in plies if lb in p.stem.lower() and "3dgs" in p.stem.lower()), None)
        mesh = next((p for p in plies if lb in p.stem.lower() and "mesh" in p.stem.lower() and p != gauss), None)
        if gauss and mesh:
            add(base, gauss, mesh, pcd)

    # Subfolder layout: each child directory contains one 3dgs ply / mesh ply / pcd.
    for d in [c for c in children if c.is_dir()]:
        files = [f for f in d.rglob("*") if f.is_file()]
        gauss = next((f for f in files if f.suffix.lower() == ".ply" and "3dgs" in f.name.lower()), None)
        mesh = next((f for f in files if f.suffix.lower() == ".ply" and "mesh" in f.name.lower() and f != gauss), None)
        pcd = next((f for f in files if f.suffix.lower() == ".pcd"), None)
        if gauss and mesh and pcd:
            add(d.name, gauss, mesh, pcd)

    # Direct single-scene folder convenience: input-dir itself is the export folder.
    if not groups:
        files = [f for f in root.iterdir() if f.is_file()]
        gauss = next((f for f in files if f.suffix.lower() == ".ply" and "3dgs" in f.name.lower()), None)
        mesh = next((f for f in files if f.suffix.lower() == ".ply" and "mesh" in f.name.lower() and f != gauss), None)
        pcd = next((f for f in files if f.suffix.lower() == ".pcd"), None)
        if gauss and mesh:
            add(root.name, gauss, mesh, pcd)
    return {"root": str(root), "groups": groups}


def missing_dependencies() -> list[str]:
    missing = []
    for module in CONVERTER_MODULES:
        try:
            __import__(module)
        except Exception:
            missing.append(module)
    return missing


def check_dependencies() -> int:
    missing = missing_dependencies()
    if not missing:
        print("PASS: all Q9000 conversion dependencies are installed")
        print("modules: numpy plyfile open3d pxr msgpack scipy")
        return 0
    print("FAIL: missing Python modules: " + " ".join(missing))
    print("Install them with:")
    print("  python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt")
    print("or:")
    print("  ./scripts/setup.sh --install-python --with-converter")
    return 0


def run_cmd(cmd: list[str], log_file: Path | None = None, timeout: int = 7200) -> None:
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    output = proc.stdout + proc.stderr
    if log_file:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        log_file.write_text(output)
    if proc.returncode != 0:
        raise RuntimeError(f"command failed ({proc.returncode}): {' '.join(cmd)}\n{output[-1200:]}")


def wire_mesh_into_gauss_usda(gauss_text: str) -> str:
    """Reference mesh.usd as an invisible Xform and attach the proxy rel."""
    out = re.sub(r"custom rel proxy(?!\s*=)", "custom rel proxy = </World/mesh>", gauss_text)
    if "mesh.usd" not in out:
        idx = out.rstrip().rfind("}")
        inject = """
    def Xform "mesh" (
        prepend references = @./mesh.usd@
    )
    {
        token visibility = "invisible"
    }
"""
        out = out[:idx] + inject + out[idx:]
    return out


def render_scene_config(name: str, usdz_name: str, pos_z: float, spawn: list[float]) -> str:
    sx, sy = float(spawn[0]), float(spawn[1])
    return f"""# Generated by tools/convert_q9000_scene.py — Isaac Sim 6.2 scene config
simulation:
  headless: false
  auto_play: true
  dlss: false
  aa_mode: 4
  view_cam: true
  render_hz: 25
  window_width: 1280
  window_height: 720
scene:
  environment:
    enabled: true
    usdz_path: "/dataset/{usdz_name}"
    position: [0.0, 0.0, {pos_z:.6f}]
    orientation: [0.0, 0.0, 0.0]
    scale: [1.0, 1.0, 1.0]
    add_collision: true
    keep_invisible_collision_meshes: true
  use_default_ground: true
  ground_z_offset: -0.02
  physics:
    collision_approximation: none
    contact_offset: 0.08
    rest_offset: 0.01
quadruped:
  robot_type: "go2"
  prim_path: "/World/Quadruped"
  position: [{sx:.4f}, {sy:.4f}, 0.8]
lighting:
  dome_intensity: 1000.0
  distant_intensity: 800.0
sensor_suite:
  enabled: true
  calibration_dir: "calibration/odin1_go2"
  camera_render_scale: 0.5
  camera_depth: true
bridge:
  host: "0.0.0.0"
  port: 9090
  pose_rate: 50
  pointcloud_rate: 10
  image_rate: 10
  image_quality: 50
  depth_rate: 5
  depth_max_mm: 20000
control:
  linear_speed: 3.0
  lateral_speed: 3.0
  yaw_speed: 3.0
"""


def print_plan(name: str, gauss: Path, mesh: Path, pcd: Path | None, args: argparse.Namespace) -> None:
    print(f"[{name}] DRY RUN — input files:")
    print(f"  gauss: {gauss}")
    print(f"  mesh:  {mesh}")
    print(f"  pcd:   {pcd if pcd else '(none)'}")
    print(f"[{name}] would run 5-step pipeline:")
    print("  1/5 3DGS PLY -> NuRec USDZ")
    if pcd and not args.no_map:
        print("  2/5 mesh + PCD -> collision mesh.usd + 2D occupancy map")
    else:
        print("  2/5 mesh -> collision mesh.usd (map generation skipped)")
    print(f"  3/5 pack {args.dataset_dir}/{name}_gaussroot.usdz with invisible mesh proxy")
    if args.mode == "nav" and pcd and not args.no_map:
        print(f"  4/5 install {name}_sim.pgm/.yaml and generate r2s2r/configs/go2_{name}_62.yaml")
    elif args.mode == "tabletop":
        print("  4/5 print Fast-RUA real_table scene wiring snippet (no config overwrite):")
        print("      task: real_table")
        print(f"      scene_usdz: /dataset/{name}_gaussroot.usdz")
    else:
        print("  4/5 map/config installation skipped")
    print("  5/5 scene ready")


def convert_one_scene(name: str, gauss: str | Path, mesh: str | Path, pcd: str | Path | None,
                      args: argparse.Namespace) -> dict:
    """Run the same 5-step conversion pipeline as webui/server.py."""
    if not NAME_RE.match(name):
        raise ValueError(f"invalid scene name {name!r}; use lowercase letters, digits, underscore ([a-z0-9_]{{2,40}})")
    gauss_p = Path(gauss).expanduser().resolve()
    mesh_p = Path(mesh).expanduser().resolve()
    pcd_p = Path(pcd).expanduser().resolve() if pcd else None
    for label, path in (("gauss", gauss_p), ("mesh", mesh_p), ("pcd", pcd_p)):
        if path is not None and not path.is_file():
            raise ValueError(f"{label} file not found: {path}")

    dataset_dir = Path(args.dataset_dir).expanduser().resolve()
    build_dir = dataset_dir / f"{name}_build"
    logs_dir = REPO / "webui" / "runtime"
    if args.dry_run:
        print_plan(name, gauss_p, mesh_p, pcd_p, argparse.Namespace(**{**vars(args), "dataset_dir": dataset_dir}))
        return {"name": name, "dry_run": True}

    missing = missing_dependencies()
    if missing:
        raise RuntimeError("missing conversion dependencies: " + " ".join(missing) +
                           "\nInstall with: python3 -m pip install -r docs/mt-r2s/mindx2isaacsim/requirements.txt")

    build_dir.mkdir(parents=True, exist_ok=True)
    dataset_dir.mkdir(parents=True, exist_ok=True)
    print(f"[{name}] 1/5 3DGS PLY -> NuRec USDZ")
    nurec_usdz = build_dir / f"{name}_nurec.usdz"
    module_dir = REPO / "docs" / "mt-r2s" / "mindx2isaacsim"
    code = (
        "import sys; sys.path.insert(0, " + repr(str(module_dir)) + "); "
        "from ply_to_usdz import convert_ply_to_usdz; "
        "convert_ply_to_usdz(" + repr(str(gauss_p)) + ", " + repr(str(nurec_usdz)) + ")"
    )
    run_cmd([sys.executable, "-c", code], logs_dir / f"convert_{name}_nurec.log")
    if not nurec_usdz.exists():
        raise RuntimeError(f"3DGS conversion did not produce {nurec_usdz}")

    scene_usdz = build_dir / f"{name}.usdz"
    have_map = bool(pcd_p) and not args.no_map
    if have_map:
        print(f"[{name}] 2/5 mesh + PCD -> collision mesh + 2D occupancy map")
        run_cmd([sys.executable, str(REPO / "tools" / "build_scan_scene.py"),
                 "--name", name, "--mesh", str(mesh_p), "--pcd", str(pcd_p),
                 "--out-dir", str(build_dir)], logs_dir / f"convert_{name}_scene.log")
    else:
        print(f"[{name}] 2/5 mesh -> collision mesh (occupancy map skipped)")
        code = (
            "import sys; sys.path.insert(0, " + repr(str(REPO / "tools")) + "); "
            "from build_scan_scene import write_usdz; "
            "write_usdz(" + repr(str(mesh_p)) + ", None, " + repr(str(scene_usdz)) + ", 0.08, 0.0, 1, 8000000)"
        )
        run_cmd([sys.executable, "-c", code], logs_dir / f"convert_{name}_scene.log")
    if not scene_usdz.exists():
        raise RuntimeError(f"mesh conversion did not produce {scene_usdz}")

    print(f"[{name}] 3/5 pack gaussroot USDZ and wire invisible mesh proxy")
    final_usdz = dataset_dir / f"{name}_gaussroot.usdz"
    with zipfile.ZipFile(nurec_usdz) as zn, zipfile.ZipFile(scene_usdz) as zm, \
            zipfile.ZipFile(final_usdz, "w", zipfile.ZIP_STORED) as zo:
        gauss_bytes = zn.read("gauss.usda")
        nurec_name = next(n for n in zn.namelist() if n.endswith(".nurec"))
        mesh_inner = next((n for n in zm.namelist() if n.endswith((".usdc", ".usd", ".usda"))), None)
        if mesh_inner is None:
            raise RuntimeError("scene USDZ does not contain a mesh USD file")
        zo.writestr("gauss.usda", wire_mesh_into_gauss_usda(gauss_bytes.decode("utf-8")))
        zo.writestr(nurec_name, zn.read(nurec_name))
        zo.writestr("mesh.usd", zm.read(mesh_inner))

    result = {
        "name": name, "mode": args.mode, "usdz": str(final_usdz),
        "build_dir": str(build_dir), "dataset_dir": str(dataset_dir),
    }

    meta_file = build_dir / f"{name}_meta.json"
    meta = json.loads(meta_file.read_text()) if meta_file.exists() else {}
    if args.mode == "nav":
        print(f"[{name}] 4/5 install navigation map and generated scene config")
        maps_dir = REPO / "integrations" / "ons2" / "maps"
        maps_dir.mkdir(parents=True, exist_ok=True)
        map_yaml_out = None
        if have_map:
            for suffix in (".pgm", ".yaml"):
                src = build_dir / f"{name}_sim{suffix}"
                if src.exists():
                    (maps_dir / src.name).write_bytes(src.read_bytes())
                    if suffix == ".yaml":
                        map_yaml_out = str(maps_dir / src.name)
            spawn = meta.get("spawn_xy", [0.0, 0.0])
            pos_z = float(meta.get("scene_position_z", 0.0))
            cfg_path = REPO / "r2s2r" / "configs" / f"go2_{name}_62.yaml"
            cfg_path.write_text(render_scene_config(name, final_usdz.name, pos_z, spawn))
            result.update({"config": str(cfg_path), "map_yaml": map_yaml_out,
                           "map_pgm": str(maps_dir / f"{name}_sim.pgm")})
        else:
            cfg_path = REPO / "r2s2r" / "configs" / f"go2_{name}_62.yaml"
            cfg_path.write_text(render_scene_config(name, final_usdz.name, 0.0, [0.0, 0.0]))
            result.update({"config": str(cfg_path), "map_yaml": None,
                           "warning": "no PCD supplied; occupancy map not generated"})
    else:
        print(f"[{name}] 4/5 Fast-RUA tabletop wiring (no config overwrite)")
        snippet = f"""# Fast-RUA real_table scene wiring
# Add or update these keys in r2s2r/configs/franka_rua_62.yaml:
task: real_table
scene_usdz: /dataset/{name}_gaussroot.usdz
# Tune only if the exported scan origin does not already align the tabletop:
# scene_position: [0.0, 0.0, 0.23354]
"""
        result["tabletop_snippet"] = snippet
        print(snippet)

    print(f"[{name}] 5/5 scene ready: {final_usdz}")
    return result


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Convert Q9000 + MindCloudX AI 3DGS/mesh/PCD exports into MT-Real2Sim scenes.",
        formatter_class=argparse.RawTextHelpFormatter,
    )
    ap.add_argument("--name", help="scene name ([a-z0-9_]{2,40}); defaults to scanned suggestion")
    ap.add_argument("--gauss", help="single-scene 3DGS .ply file")
    ap.add_argument("--mesh", help="single-scene mesh .ply file")
    ap.add_argument("--pcd", help="single-scene point-cloud .pcd file (optional for tabletop)")
    ap.add_argument("--input-dir", help="map-pack folder to scan")
    ap.add_argument("--batch", action="store_true", help="convert every detected scene in --input-dir")
    ap.add_argument("--mode", choices=["nav", "tabletop"], default="nav", help="target scene type (default: nav)")
    ap.add_argument("--dataset-dir", default=str(REPO / "dataset"), help="output dataset directory (default: ./dataset)")
    ap.add_argument("--no-map", action="store_true", help="skip occupancy-map generation")
    ap.add_argument("--dry-run", action="store_true", help="print detected inputs and planned outputs without converting")
    ap.add_argument("--check-deps", action="store_true", help="check Python conversion dependencies and exit")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    if args.check_deps:
        return check_dependencies()

    jobs = []
    if args.gauss or args.mesh:
        if not (args.gauss and args.mesh):
            raise SystemExit("--gauss and --mesh must be supplied together")
        name = args.name or suggest_scene_name(Path(args.gauss).parent.name or "scene")
        jobs.append({"title": name, "suggested": name, "gauss": args.gauss, "mesh": args.mesh, "pcd": args.pcd or ""})
    elif args.input_dir:
        scanned = scan_convert_sets(args.input_dir)
        groups = scanned["groups"]
        if not groups:
            raise SystemExit(f"no Q9000 export sets found in {args.input_dir}")
        print(f"scan root: {scanned['root']}")
        for i, group in enumerate(groups, 1):
            print(f"detected {i}: {group['title']} -> {group['suggested']} "
                  f"({group['gauss']}, {group['mesh']}, {group['pcd'] or 'no pcd'})")
        if len(groups) > 1 and not args.batch:
            raise SystemExit("multiple scenes detected; rerun with --batch or provide explicit --gauss/--mesh files")
        jobs = groups
    else:
        raise SystemExit("provide either --gauss/--mesh or --input-dir; see --help")

    results = []
    used_names = set()
    if args.name and not NAME_RE.match(args.name):
        raise SystemExit(f"invalid --name {args.name!r}; use lowercase letters, digits, underscore ([a-z0-9_]{{2,40}})")
    for i, job in enumerate(jobs, 1):
        base = args.name if len(jobs) == 1 and args.name else job.get("suggested") or suggest_scene_name(job["title"], i)
        name = re.sub(r"[^a-z0-9]+", "_", base.lower()).strip("_") or f"scene_{i}"
        if not NAME_RE.match(name):
            name = f"scene_{i}"
        if name in used_names:
            name = f"{name}_{i}"
        used_names.add(name)
        print(f"\n=== converting {i}/{len(jobs)}: {name} ===")
        results.append(convert_one_scene(name, job["gauss"], job["mesh"], job.get("pcd") or None, args))

    print("\nConversion summary:")
    print(json.dumps(results, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(1)
