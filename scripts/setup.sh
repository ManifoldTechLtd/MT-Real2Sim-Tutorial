#!/usr/bin/env bash
# MT-Real2Sim one-click environment, Docker image, Python dependency, and asset setup.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATASET_DIR="$REPO_ROOT/dataset"
MODELS_DIR="$REPO_ROOT/models"
ASSETS_DIR=""
DO_CHECK=0
DO_BUILD_ISAAC=0
DO_BUILD_ROS2=0
DO_INSTALL_PYTHON=0
DO_INIT_ASSETS=0
DO_ALL=0
WITH_CONVERTER=0
NO_PULL=0

usage() {
  cat <<'USAGE'
MT-Real2Sim one-click setup

Quick onboarding:
  1. ./scripts/setup.sh --check
  2. ./scripts/setup.sh --all
  3. python3 webui/server.py --port 8766

Usage:
  ./scripts/setup.sh [flags]

Flags:
  --check                  Diagnose Docker, GPU, images, Python packages, and assets (read-only)
  --build-isaac            Pull nvcr.io/nvidia/isaac-sim:6.2.0 and build r2s2r-isaac:6.2.0
  --build-ros2             Build isaac_nav_ros2:jazzy from docker/Dockerfile.ros2
  --install-python         Install host Python dependency pyyaml
  --with-converter         With --install-python, also install Q9000 conversion requirements
  --no-pull                Skip pulling pre-built ghcr.io images and always build locally
  --init-assets            Create dataset/models directories and copy USDZ assets from --assets-dir
  --assets-dir <dir>       Directory containing downloaded USDZ/model assets (default: ./dataset)
  --all                    Run check, build both images, install Python deps, init assets, and xhost setup
  -h, --help               Show this help

Examples:
  ./scripts/setup.sh --check
  ./scripts/setup.sh --build-isaac
  ./scripts/setup.sh --install-python --with-converter
  ./scripts/setup.sh --init-assets --assets-dir ~/Downloads/mt-real2sim-assets
USAGE
}

log() { printf '[setup] %s\n' "$*"; }
warn() { printf '[setup] WARN: %s\n' "$*" >&2; }
fail() { printf '[setup] ERROR: %s\n' "$*" >&2; exit 1; }
need_repo_file() { [[ -e "$REPO_ROOT/$1" ]] || fail "missing repo file: $1"; }

run_check() {
  local pass=0 warn_count=0 fail_count=0
  local missing_converter=()

  echo "== MT-Real2Sim environment check =="
  check_item() {
    local label="$1" status="$2" detail="$3"
    case "$status" in
      PASS) pass=$((pass+1)); printf 'PASS  %-28s %s\n' "$label" "$detail" ;;
      WARN) warn_count=$((warn_count+1)); printf 'WARN  %-28s %s\n' "$label" "$detail" ;;
      FAIL) fail_count=$((fail_count+1)); printf 'FAIL  %-28s %s\n' "$label" "$detail" ;;
    esac
  }

  if command -v docker >/dev/null 2>&1; then
    check_item "docker" PASS "$(docker --version 2>/dev/null | head -1)"
  else
    check_item "docker" FAIL "not found; install Docker Engine first"
  fi

  if docker compose version >/dev/null 2>&1; then
    check_item "docker compose v2" PASS "$(docker compose version 2>/dev/null | head -1)"
  else
    check_item "docker compose v2" FAIL "not available; install the Docker Compose plugin"
  fi

  if command -v nvidia-smi >/dev/null 2>&1; then
    check_item "NVIDIA driver" PASS "$(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null | head -1)"
  else
    check_item "NVIDIA driver" FAIL "nvidia-smi not found; install NVIDIA driver >= 570.169"
  fi

  if command -v nvidia-container-toolkit >/dev/null 2>&1 || [[ -e /usr/bin/nvidia-container-toolkit ]]; then
    check_item "nvidia-container-toolkit" PASS "installed"
  elif docker info 2>/dev/null | grep -qi nvidia; then
    check_item "nvidia-container-toolkit" PASS "NVIDIA runtime visible to Docker"
  else
    check_item "nvidia-container-toolkit" WARN "not detected; GPU containers may not start"
  fi

  if docker image inspect r2s2r-isaac:6.2.0 >/dev/null 2>&1; then
    check_item "r2s2r-isaac:6.2.0" PASS "image present"
  else
    check_item "r2s2r-isaac:6.2.0" WARN "missing; run ./scripts/setup.sh --build-isaac"
  fi

  if docker image inspect isaac_nav_ros2:jazzy >/dev/null 2>&1; then
    check_item "isaac_nav_ros2:jazzy" PASS "image present"
  else
    check_item "isaac_nav_ros2:jazzy" WARN "missing; run ./scripts/setup.sh --build-ros2"
  fi

  local required_assets=(inspection_rm_v2_gaussroot.usdz robomaster_visual.usdz rua_table_gaussroot.usdz)
  local missing_assets=()
  local asset
  for asset in "${required_assets[@]}"; do
    [[ -e "$DATASET_DIR/$asset" ]] || missing_assets+=("$asset")
  done
  if ((${#missing_assets[@]} == 0)); then
    check_item "dataset assets" PASS "$DATASET_DIR"
  else
    check_item "dataset assets" WARN "missing in $DATASET_DIR: ${missing_assets[*]}"
  fi

  local missing_models=()
  if ! find "$REPO_ROOT/models/isaac_franka_62" -maxdepth 2 -type f \( -name '*.usd' -o -name '*.usda' -o -name '*.usdc' \) -print -quit 2>/dev/null | grep -q .; then
    missing_models+=("models/isaac_franka_62")
  fi
  if ! { [[ -f "$REPO_ROOT/models/Fast-RUA-4B-SFT/config.json" ]] && find "$REPO_ROOT/models/Fast-RUA-4B-SFT" -maxdepth 1 -name '*.safetensors' -print -quit 2>/dev/null | grep -q .; }; then
    missing_models+=("models/Fast-RUA-4B-SFT")
  fi
  local sam_ok=1
  local sam_candidate
  for sam_candidate in "$REPO_ROOT/models/sam3/sam3" "$REPO_ROOT/models/sam3"; do
    if [[ -f "$sam_candidate/config.json" ]] && { [[ -f "$sam_candidate/model.safetensors" ]] || [[ -f "$sam_candidate/sam3.pt" ]]; }; then
      sam_ok=0
      break
    fi
  done
  if ((sam_ok != 0)); then
    missing_models+=("models/sam3")
  fi
  if ((${#missing_models[@]} == 0)); then
    check_item "robot/model weights" PASS "$MODELS_DIR"
  else
    check_item "robot/model weights" WARN "missing or incomplete: ${missing_models[*]}"
  fi

  if command -v python3 >/dev/null 2>&1; then
    check_item "python3" PASS "$(python3 --version 2>&1)"
  else
    check_item "python3" FAIL "not found"
  fi

  if python3 -c 'import yaml' >/dev/null 2>&1; then
    check_item "python pyyaml" PASS "installed"
  else
    check_item "python pyyaml" WARN "missing; run ./scripts/setup.sh --install-python"
  fi

  local mod
  for mod in numpy plyfile open3d pxr msgpack scipy; do
    if ! python3 -c "import $mod" >/dev/null 2>&1; then
      missing_converter+=("$mod")
    fi
  done
  if ((${#missing_converter[@]} == 0)); then
    check_item "Q9000 converter deps" PASS "numpy plyfile open3d pxr msgpack scipy"
  else
    check_item "Q9000 converter deps" WARN "missing modules: ${missing_converter[*]}"
  fi

  echo
  echo "Summary: PASS=$pass WARN=$warn_count FAIL=$fail_count"
  if ((fail_count > 0)); then
    echo "Next step: install the failed system prerequisites, then rerun ./scripts/setup.sh --check"
  elif ! docker image inspect r2s2r-isaac:6.2.0 >/dev/null 2>&1; then
    echo "Next step: ./scripts/setup.sh --build-isaac"
  elif ((${#missing_assets[@]} > 0 || ${#missing_models[@]} > 0)); then
    echo "Next step: ./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets"
  elif ((${#missing_converter[@]} > 0)); then
    echo "Next step: ./scripts/setup.sh --install-python --with-converter"
  else
    echo "Next step: python3 webui/server.py --port 8766"
  fi
}

build_isaac() {
  need_repo_file docker/Dockerfile.isaac62
  command -v docker >/dev/null 2>&1 || fail "docker is not installed"
  log "pulling nvcr.io/nvidia/isaac-sim:6.2.0"
  if ! docker pull nvcr.io/nvidia/isaac-sim:6.2.0; then
    warn "pull failed. If NGC authentication is required, run: docker login nvcr.io"
    fail "unable to pull nvcr.io/nvidia/isaac-sim:6.2.0"
  fi
  log "building r2s2r-isaac:6.2.0"
  docker build -f "$REPO_ROOT/docker/Dockerfile.isaac62" -t r2s2r-isaac:6.2.0 "$REPO_ROOT/docker"
}

build_ros2() {
  need_repo_file docker/Dockerfile.ros2
  command -v docker >/dev/null 2>&1 || fail "docker is not installed"
  local remote="${MT_ROS2_IMAGE:-ghcr.io/manifoldtechltd/isaac_nav_ros2:jazzy}"
  if ((NO_PULL)); then
    log "skipping pre-built image pull (--no-pull)"
  elif docker pull "$remote"; then
    log "using pre-built image $remote"
    docker tag "$remote" isaac_nav_ros2:jazzy
    return 0
  else
    log "pre-built image unavailable; falling back to local build"
  fi
  log "building isaac_nav_ros2:jazzy"
  docker build -f "$REPO_ROOT/docker/Dockerfile.ros2" -t isaac_nav_ros2:jazzy "$REPO_ROOT/docker"
}

install_python() {
  command -v python3 >/dev/null 2>&1 || fail "python3 is not installed"
  local pip_user=(--user)
  if [[ -n "${VIRTUAL_ENV:-}" || -n "${CONDA_PREFIX:-}" ]]; then
    pip_user=()
  fi
  log "installing host Python dependency: pyyaml"
  python3 -m pip install "${pip_user[@]}" pyyaml
  if ((WITH_CONVERTER)); then
    need_repo_file docs/mt-r2s/mindx2isaacsim/requirements.txt
    log "installing Q9000 converter dependencies"
    python3 -m pip install "${pip_user[@]}" -r "$REPO_ROOT/docs/mt-r2s/mindx2isaacsim/requirements.txt"
  fi
}

repack_inspection_gaussroot() {
  local src="$DATASET_DIR/inspection_rm_v2.usdz"
  local dest="$DATASET_DIR/inspection_rm_v2_gaussroot.usdz"
  [[ -f "$src" && ! -e "$dest" ]] || return 0
  log "repacking inspection_rm_v2.usdz with gauss.usda as the USDZ root layer"
  python3 - "$src" "$dest" <<'PYZIP'
import sys
import zipfile
from pathlib import Path

src = Path(sys.argv[1])
dest = Path(sys.argv[2])
tmp = dest.with_suffix(dest.suffix + ".tmp")
with zipfile.ZipFile(src) as zin:
    names = zin.namelist()
    if "gauss.usda" not in names:
        raise SystemExit(f"{src} does not contain gauss.usda")
    ordered = ["gauss.usda"]
    ordered += [n for n in names if n.endswith(".nurec")]
    if "mesh.usd" in names:
        ordered.append("mesh.usd")
    ordered += [n for n in names if n not in ordered and n != "default.usda"]
    with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_STORED) as zout:
        for name in ordered:
            zout.writestr(name, zin.read(name))
tmp.replace(dest)
PYZIP
  log "created $dest"
}

print_asset_guide() {
  cat <<'GUIDE'

Expected assets:
  ONS2 navigation:
    - inspection_rm_v2_gaussroot.usdz  (RM arena; inspection_rm_v2.usdz is automatically repacked to this root layout)
    - robomaster_visual.usdz           (RoboMaster visual model)
  Fast-RUA manipulation:
    - rua_table_gaussroot.usdz         (scanned tabletop scene)
    - models/isaac_franka_62/          (Franka USD assets)
    - models/Fast-RUA-4B-SFT/          (Fast-RUA VLM checkpoint)
    - models/sam3/                     (SAM3 checkpoint)

Scene/robot USDZ assets are distributed as project release attachments. Download them from
the project Releases page into a staging directory, then copy them like this:
  cp /path/to/downloaded/inspection_rm_v2*.usdz ./dataset/
  cp /path/to/downloaded/robomaster_visual.usdz ./dataset/
  cp /path/to/downloaded/rua_table_gaussroot.usdz ./dataset/

Expected Franka/Odin asset files under models/isaac_franka_62/:
  franka_flattened.usda
  franka/franka.usda
  odin1_3d.usd

Model checkpoints can be downloaded with Hugging Face CLI from the repository root:
  python3 -m pip install --user -U huggingface_hub
  hf download Haodong082399/Fast-RUA-4B-SFT --local-dir models/Fast-RUA-4B-SFT
  hf download facebook/sam3 --local-dir models/sam3/sam3
  # facebook/sam3 is gated: request access and run hf auth login first.

Verify release hashes when available:
  sha256sum ./dataset/robomaster_visual.usdz ./dataset/inspection_rm_v2*.usdz
  # Compare with assets/rm/README.md
GUIDE
}

init_assets() {
  local src="${ASSETS_DIR:-$DATASET_DIR}"
  mkdir -p "$DATASET_DIR" "$MODELS_DIR/isaac_franka_62" "$MODELS_DIR/Fast-RUA-4B-SFT" "$MODELS_DIR/sam3"
  log "created $DATASET_DIR and model directories under $MODELS_DIR"
  if [[ -d "$src" ]]; then
    local found=0 f base dest
    while IFS= read -r -d '' f; do
      base="$(basename "$f")"
      dest="$DATASET_DIR/$base"
      if [[ "$(readlink -f "$f")" == "$(readlink -f "$dest" 2>/dev/null || true)" ]]; then
        continue
      fi
      if [[ -e "$dest" ]]; then
        warn "keeping existing $dest; not overwriting"
      else
        local part="${dest}.part"
        rm -f "$part"
        cp -a "$f" "$part" && mv -f "$part" "$dest"
        log "copied $base -> $dest"
      fi
      found=$((found+1))
    done < <(find "$src" -type f -name '*.usdz' -print0 2>/dev/null)
    log "found $found USDZ file(s) in $src"
  else
    warn "assets directory does not exist: $src"
  fi
  repack_inspection_gaussroot
  print_asset_guide
}

while (($#)); do
  case "$1" in
    --check) DO_CHECK=1 ;;
    --build-isaac) DO_BUILD_ISAAC=1 ;;
    --build-ros2) DO_BUILD_ROS2=1 ;;
    --install-python) DO_INSTALL_PYTHON=1 ;;
    --with-converter) WITH_CONVERTER=1 ;;
    --no-pull) NO_PULL=1 ;;
    --init-assets) DO_INIT_ASSETS=1 ;;
    --assets-dir) shift; [[ $# -gt 0 ]] || fail "--assets-dir requires a value"; ASSETS_DIR="$1" ;;
    --all) DO_ALL=1 ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown flag: $1 (use --help)" ;;
  esac
  shift
done

if ((DO_ALL)); then
  DO_CHECK=1
  DO_BUILD_ISAAC=1
  DO_BUILD_ROS2=1
  DO_INSTALL_PYTHON=1
  WITH_CONVERTER=1
  DO_INIT_ASSETS=1
fi

if ((DO_CHECK + DO_BUILD_ISAAC + DO_BUILD_ROS2 + DO_INSTALL_PYTHON + DO_INIT_ASSETS == 0)); then
  usage
  exit 0
fi

((DO_CHECK)) && run_check
((DO_BUILD_ISAAC)) && build_isaac
((DO_BUILD_ROS2)) && build_ros2
((DO_INSTALL_PYTHON)) && install_python
((DO_INIT_ASSETS)) && init_assets

if ((DO_ALL)) && [[ -n "${DISPLAY:-}" ]] && command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || warn "xhost +local:docker failed; GUI containers may need manual xhost setup"
  log "xhost +local:docker configured (best effort)"
fi

log "done"
