#!/usr/bin/env bash
# MT-Real2Sim release asset publisher.
# Verifies SHA-256 of the public USDZ assets against scripts/assets_manifest.json,
# then uploads them to the GitHub Release using the REST API (no gh CLI required).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MANIFEST="$REPO_ROOT/scripts/assets_manifest.json"
OWNER="ManifoldTechLtd"
REPO="MT-Real2Sim-Tutorial"
TAG="v0.2.1"
DATASET_DIR="$REPO_ROOT/dataset"
REPLACE=0

usage() {
  cat <<'USAGE'
Publish MT-Real2Sim USDZ assets to the GitHub Release.

Usage:
  ./scripts/publish_release_assets.sh [--tag v0.2.1] [--dataset-dir ./dataset] [--replace]

Requires:
  GITHUB_TOKEN environment variable with repo scope.
USAGE
}

log() { printf '[publish] %s\n' "$*"; }
fail() { printf '[publish] ERROR: %s\n' "$*" >&2; exit 1; }

while (($#)); do
  case "$1" in
    --tag) shift; [[ $# -gt 0 ]] || fail "--tag requires a value"; TAG="$1" ;;
    --dataset-dir) shift; [[ $# -gt 0 ]] || fail "--dataset-dir requires a value"; DATASET_DIR="$1" ;;
    --replace) REPLACE=1 ;;
    -h|--help) usage; exit 0 ;;
    *) fail "unknown flag: $1" ;;
  esac
  shift
done

[[ -n "${GITHUB_TOKEN:-}" ]] || fail "GITHUB_TOKEN is not set"
command -v curl >/dev/null 2>&1 || fail "curl is not installed"
command -v python3 >/dev/null 2>&1 || fail "python3 is not installed"
[[ -f "$MANIFEST" ]] || fail "manifest not found: $MANIFEST"

AUTH="Authorization: Bearer $GITHUB_TOKEN"
API="https://api.github.com/repos/$OWNER/$REPO"

# 1. Verify every asset exists locally and matches its manifest SHA-256.
log "verifying local asset integrity against $MANIFEST"
python3 - "$MANIFEST" "$DATASET_DIR" <<'PYVERIFY'
import hashlib, json, sys
from pathlib import Path

manifest = json.loads(Path(sys.argv[1]).read_text())
dataset = Path(sys.argv[2])
failed = False
for asset in manifest["assets"]:
    path = dataset / asset["name"]
    if not path.is_file():
        print(f"[publish] ERROR: missing {path}", file=sys.stderr)
        failed = True
        continue
    digest = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            digest.update(chunk)
    actual = digest.hexdigest()
    if actual != asset["sha256"]:
        print(f"[publish] ERROR: sha256 mismatch for {asset['name']}: {actual} != {asset['sha256']}", file=sys.stderr)
        failed = True
    else:
        print(f"[publish] verified {asset['name']} ({asset['size_mb']} MB)")
if failed:
    sys.exit(1)
PYVERIFY

# 2. Resolve or create the release.
log "resolving release $TAG"
release_json=$(curl -fsS -H "$AUTH" -H "Accept: application/vnd.github+json" "$API/releases/tags/$TAG" 2>/dev/null || true)
if [[ -z "$release_json" ]]; then
  log "release $TAG not found; creating it"
  payload=$(python3 -c "import json,sys; print(json.dumps({'tag_name':sys.argv[1],'name':sys.argv[1],'draft':False,'prerelease':False}))" "$TAG")
  release_json=$(curl -fsS -X POST -H "$AUTH" -H "Accept: application/vnd.github+json" -H "Content-Type: application/json" -d "$payload" "$API/releases") \
    || fail "unable to create release $TAG"
fi
release_id=$(python3 -c "import json,sys; print(json.loads(sys.argv[1])['id'])" "$release_json")
upload_url=$(python3 -c "import json,sys; print(json.loads(sys.argv[1])['upload_url'].split('{')[0])" "$release_json")
existing=$(curl -fsS -H "$AUTH" -H "Accept: application/vnd.github+json" "$API/releases/$release_id/assets?per_page=100" || fail "unable to list release assets")

# 3. Upload each asset (skipping existing names unless --replace).
python3 - "$MANIFEST" "$DATASET_DIR" <<'PYLIST' | while IFS=$'\t' read -r name path; do
import json, sys
from pathlib import Path
manifest = json.loads(Path(sys.argv[1]).read_text())
dataset = Path(sys.argv[2])
for asset in manifest["assets"]:
    print(f"{asset['name']}\t{dataset / asset['name']}")
PYLIST
  if python3 -c "import json,sys; sys.exit(0 if any(a['name']==sys.argv[2] for a in json.loads(sys.argv[1])) else 1)" "$existing" "$name"; then
    if ((REPLACE)); then
      asset_id=$(python3 -c "import json,sys; print(next(a['id'] for a in json.loads(sys.argv[1]) if a['name']==sys.argv[2]))" "$existing" "$name")
      log "deleting existing asset $name (id $asset_id) for replacement"
      curl -fsS -X DELETE -H "$AUTH" "$API/releases/assets/$asset_id" >/dev/null || fail "unable to delete asset $name"
    else
      log "skipping $name (already uploaded; use --replace to overwrite)"
      continue
    fi
  fi
  size=$(stat -c%s "$path")
  log "uploading $name ($size bytes)"
  curl -fsS --retry 3 -X POST -H "$AUTH" -H "Content-Type: application/octet-stream" \
    --data-binary "@$path" "${upload_url}?name=${name}" >/dev/null \
    || fail "upload failed for $name"
  log "uploaded $name"
done

log "all assets published to release $TAG"
