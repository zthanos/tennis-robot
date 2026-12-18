#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad="${OPENSCAD_BIN:-openscad}"
out="$here/../../docs/mechanism/p2-108d-renders"
mkdir -p "$out"
for a in -3 0 20; do
  label="${a/-/m}"
  "$openscad" -q --render --imgsize=1800,1200 \
    --camera=920,-980,560,385,0,110 \
    -o "$out/p2108d_${label}_close.png" -D "angle=$a" "$here/p2108d-review-scene.scad"
done
"$openscad" -q --render --imgsize=1800,1200 \
  --camera=980,-1040,650,385,0,125 \
  -o "$out/p2108d_exploded.png" -D 'angle=0' -D 'explode=1' "$here/p2108d-review-scene.scad"
python3 "$here/annotate-p2108d-renders.py" "$out"
printf 'P2-108d close-up review renders: %s\n' "$out"
