#!/usr/bin/env bash
set -euo pipefail

OPENSCAD_BIN="${OPENSCAD_BIN:-openscad}"
root="$(cd "$(dirname "$0")" && pwd)"
out="$root/.p2108f-full-robot-qa"
mkdir -p "$out"

"$OPENSCAD_BIN" -o "$out/context.stl" -D 'part="context"' "$root/p2108f-full-robot-qa.scad" >/dev/null
for angle in $(seq -3 20); do
  for item in moving actuator; do
    "$OPENSCAD_BIN" -o "$out/${item}_${angle}.stl" -D "part=\"$item\"" -D "angle=$angle" "$root/p2108f-full-robot-qa.scad" >/dev/null
    target="$out/collision_${item}_context_${angle}.stl"; rm -f "$target"
    "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_${item}_context\"" -D "angle=$angle" "$root/p2108f-full-robot-qa.scad" >/dev/null 2>&1 || true
  done
done

target="$out/collision_fixed_nonarch.stl"; rm -f "$target"
"$OPENSCAD_BIN" -o "$target" -D 'part="collision_fixed_nonarch"' "$root/p2108f-full-robot-qa.scad" >/dev/null 2>&1 || true
for angle in -3 0; do
  for lane in center left right; do
    target="$out/collision_ball_${lane}_context_${angle}.stl"; rm -f "$target"
    "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_ball_${lane}_context\"" -D "angle=$angle" "$root/p2108f-full-robot-qa.scad" >/dev/null 2>&1 || true
  done
done
for angle in 15 20; do
  target="$out/collision_ball_launch_context_${angle}.stl"; rm -f "$target"
  "$OPENSCAD_BIN" -o "$target" -D 'part="collision_ball_launch_context"' -D "angle=$angle" "$root/p2108f-full-robot-qa.scad" >/dev/null 2>&1 || true
done

UV_CACHE_DIR="${UV_CACHE_DIR:-/tmp/p2108f-uv}" uv run --with trimesh --with numpy --with scipy \
  python "$root/p2108f-full-robot-gates.py" "$out"
