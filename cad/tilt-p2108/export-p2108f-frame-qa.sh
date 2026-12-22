#!/usr/bin/env bash
set -euo pipefail

OPENSCAD_BIN="${OPENSCAD_BIN:-openscad}"
root="$(cd "$(dirname "$0")" && pwd)"
out="$root/.p2108f-frame-qa"
mkdir -p "$out"

for angle in $(seq -3 20); do
  "$OPENSCAD_BIN" -o "$out/printed_frame_${angle}.stl" -D 'part="printed_frame"' -D "angle=$angle" "$root/p2108f-frame-qa.scad" >/dev/null
  for pair in frame_motion frame_wheels; do
    target="$out/collision_${pair}_${angle}.stl"; rm -f "$target"
    "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_${pair}\"" -D "angle=$angle" "$root/p2108f-frame-qa.scad" >/dev/null 2>&1 || true
  done
done

for angle in -3 0; do
  for lane in center left right; do
    target="$out/collision_ball_${lane}_${angle}.stl"; rm -f "$target"
    "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_ball_${lane}\"" -D "angle=$angle" "$root/p2108f-frame-qa.scad" >/dev/null 2>&1 || true
  done
done
for angle in 15 20; do
  target="$out/collision_ball_launch_${angle}.stl"; rm -f "$target"
  "$OPENSCAD_BIN" -o "$target" -D 'part="collision_ball_launch"' -D "angle=$angle" "$root/p2108f-frame-qa.scad" >/dev/null 2>&1 || true
done

for pair in guides_wheels decks_wheels cheeks_wheels decks_guides decks_cheeks decks_bridge decks_standoffs; do
  target="$out/collision_${pair}.stl"; rm -f "$target"
  "$OPENSCAD_BIN" -o "$target" -D "part=\"collision_${pair}\"" -D 'angle=0' "$root/p2108f-frame-qa.scad" >/dev/null 2>&1 || true
done

UV_CACHE_DIR="${UV_CACHE_DIR:-/tmp/p2108f-uv}" uv run --with trimesh --with numpy \
  python "$root/p2108f-frame-gates.py" "$out"
