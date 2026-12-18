#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad="${OPENSCAD_BIN:-openscad}"
out="$here/../../docs/mechanism/p2-108c-renders"
mkdir -p "$out"
for a in -3 0 15 20; do
  label="${a/-/m}"
  "$openscad" -q --render --imgsize=1600,1000 --viewall --camera=700,-850,420,130,0,120 \
    -o "$out/p2108c_${label}_side.png" -D "part=\"assembly\"" -D "angle=$a" "$here/p2108c-bench.scad"
  "$openscad" -q --render --imgsize=1600,1000 --viewall --camera=730,-720,560,55,0,120 \
    -o "$out/p2108c_${label}_three-quarter.png" -D "part=\"assembly\"" -D "angle=$a" "$here/p2108c-bench.scad"
done
printf 'P2-108c review renders: %s\n' "$out"
