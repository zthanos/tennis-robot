#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
openscad="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/stl-p240-final"
mkdir -p "$out"
mesh="$out/p240_wheel_flange.stl"
"$openscad" --backend=Manifold --export-format binstl -q \
  -D 'part="wheel_flange"' -o "$mesh" "$here/p240-final-wheel-flange.scad"
bash "$root/cad/check-stl-printability.sh" "$mesh" 1
python3 "$here/p240-final-wheel-flange-gates.py" "$mesh"
printf 'P2-40 locked wheel flange geometry PASS: D6.8 / PCD62.4; operational release remains HOLD.\n'
