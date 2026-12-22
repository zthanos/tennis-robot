#!/usr/bin/env bash
set -euo pipefail

OPENSCAD_BIN="${OPENSCAD_BIN:-openscad}"
root="$(cd "$(dirname "$0")" && pwd)"
out="$root/.p2108f-motion-qa"
mkdir -p "$out"

for part in arch drive basket fixed_mechanism; do
  "$OPENSCAD_BIN" -o "$out/$part.stl" -D "part=\"$part\"" "$root/p2108f-motion-qa.scad"
done
for angle in $(seq -3 20); do
  for part in actuator_moving pivot_moving; do
    "$OPENSCAD_BIN" -o "$out/${part}_${angle}.stl" -D "part=\"$part\"" -D "angle=$angle" "$root/p2108f-motion-qa.scad"
  done
  for pair in actuator_arch actuator_drive actuator_basket actuator_fixed pivot_arch pivot_drive pivot_basket; do
    target="$out/collision_${pair}_${angle}.stl"
    rm -f "$target"
    "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_${pair}\"" -D "angle=$angle" \
      "$root/p2108f-motion-qa.scad" >/dev/null 2>&1 || true
  done
done

UV_CACHE_DIR="${UV_CACHE_DIR:-/tmp/p2108f-uv}" uv run --with trimesh --with numpy \
  python "$root/p2108f-motion-gates.py" "$out"
