#!/usr/bin/env bash
set -euo pipefail

OPENSCAD_BIN="${OPENSCAD_BIN:-openscad}"
root="$(cd "$(dirname "$0")" && pwd)"
out="$root/.p2108f-mesh-gates"
mkdir -p "$out"

set +e
UV_CACHE_DIR="${UV_CACHE_DIR:-/tmp/p2108f-uv}" uv run --with trimesh --with manifold3d --with numpy --with networkx \
  python "$root/p2108f-mesh-gates.py" --out "$out" --openscad "$OPENSCAD_BIN" "$@"
status=$?
set -e

# 0 = full PASS, 2 = expected negative-fixture FAIL, 3 = incomplete proof/error.
if [[ $status -eq 2 ]]; then
  exit 0
fi
exit "$status"
