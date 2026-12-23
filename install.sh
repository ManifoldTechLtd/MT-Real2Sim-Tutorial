#!/usr/bin/env bash
# MT-Real2Sim one-command bootstrapper.
#
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/ManifoldTechLtd/MT-Real2Sim-Tutorial/master/install.sh | bash
#   ./install.sh [--dir <path>] [--port <port>] [--no-browser] [--cli]
#
set -euo pipefail

REPO_URL="https://github.com/ManifoldTechLtd/MT-Real2Sim-Tutorial.git"
TARGET_DIR="$HOME/MT-Real2Sim-Tutorial"
PORT=8768
NO_BROWSER=0
CLI_MODE=0

info()  { printf '\033[0;36m[install]\033[0m %s\n' "$*"; }
ok()    { printf '\033[0;32m[install]\033[0m %s\n' "$*"; }
err()   { printf '\033[0;31m[install] ERROR:\033[0m %s\n' "$*" >&2; }

usage() {
  cat <<'USAGE'
MT-Real2Sim installer — clones the repository (if needed) and launches the
browser-based Setup Wizard.

Options:
  --dir <path>    Target directory for the repository clone
                  (default: $HOME/MT-Real2Sim-Tutorial; auto-detected when
                  run inside an existing checkout)
  --port <port>   Setup Wizard port (default: 8768)
  --no-browser    Do not open the browser automatically
  --cli           Skip the browser wizard; run ./scripts/setup.sh --check
                  with interactive guidance instead
  -h, --help      Show this help
USAGE
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dir) TARGET_DIR="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --no-browser) NO_BROWSER=1; shift ;;
    --cli) CLI_MODE=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) err "unknown argument: $1"; usage; exit 1 ;;
  esac
done

# ── 1. Prerequisites ──
if ! command -v python3 >/dev/null 2>&1; then
  err "python3 not found. On Ubuntu/Debian: sudo apt install python3"
  exit 1
fi
PYVER="$(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null || echo 0.0)"
python3 -c 'import sys; sys.exit(0 if sys.version_info >= (3, 8) else 1)' || {
  err "python3 >= 3.8 required (found $PYVER). On Ubuntu/Debian: sudo apt install python3"
  exit 1
}

# ── 2. Locate or clone the repository ──
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd || echo "")"
REPO_DIR=""
for candidate in "$PWD" "$SCRIPT_DIR"; do
  if [ -n "$candidate" ] && [ -f "$candidate/scripts/setup_wizard.py" ]; then
    REPO_DIR="$candidate"
    break
  fi
done

if [ -z "$REPO_DIR" ]; then
  if ! command -v git >/dev/null 2>&1; then
    err "git not found. On Ubuntu/Debian: sudo apt install git"
    exit 1
  fi
  if [ -d "$TARGET_DIR/.git" ] && [ -f "$TARGET_DIR/scripts/setup_wizard.py" ]; then
    info "existing checkout found at $TARGET_DIR — using it as-is (no overwrite)"
    REPO_DIR="$TARGET_DIR"
  elif [ -e "$TARGET_DIR" ] && [ -n "$(ls -A "$TARGET_DIR" 2>/dev/null)" ]; then
    err "$TARGET_DIR exists and is incomplete or not a valid checkout; remove it or pass --dir <path>"
    exit 1
  else
    TMP_CLONE="${TARGET_DIR}.tmp.$$"
    trap 'rm -rf "$TMP_CLONE"' EXIT INT TERM
    info "cloning $REPO_URL into $TARGET_DIR"
    git clone --depth 1 "$REPO_URL" "$TMP_CLONE"
    rm -rf "$TARGET_DIR"
    mv "$TMP_CLONE" "$TARGET_DIR"
    trap - EXIT INT TERM
    REPO_DIR="$TARGET_DIR"
  fi
fi
ok "repository: $REPO_DIR"

# ── 3. Headless hint ──
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  info "headless session detected — open the wizard from your workstation with an SSH tunnel:"
  printf '    ssh -L %s:127.0.0.1:%s -L 8766:127.0.0.1:8766 %s@%s\n' \
    "$PORT" "$PORT" "${USER:-user}" "$(hostname -f 2>/dev/null || hostname)"
fi

# ── 4. Launch ──
if [ "$CLI_MODE" = "1" ]; then
  info "CLI mode: running read-only environment check"
  cd "$REPO_DIR"
  bash scripts/setup.sh --check || true
  cat <<'NEXT'

Next steps:
  ./scripts/setup.sh --build-isaac      # build the Isaac Sim 6.2 image
  ./scripts/setup.sh --build-ros2       # build the ROS 2 Jazzy image (ONS2)
  ./scripts/setup.sh --init-assets --assets-dir /path/to/downloaded_assets
Or rerun this installer without --cli for the guided browser wizard.
NEXT
  exit 0
fi

WIZARD_ARGS=(--port "$PORT")
if [ "$NO_BROWSER" = "1" ]; then
  WIZARD_ARGS+=(--no-browser)
fi
info "starting the Setup Wizard on http://127.0.0.1:$PORT"
exec python3 "$REPO_DIR/scripts/setup_wizard.py" "${WIZARD_ARGS[@]}"
