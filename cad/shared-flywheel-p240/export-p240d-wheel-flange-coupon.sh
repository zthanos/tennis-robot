#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/print-coupon-p240d"
renders="$root/../docs/mechanism/p2-106d-renders"
mkdir -p "$out" "$renders"

mesh="$out/p240d_wheel_flange_coupon.stl"
"$openscad_bin" --backend=Manifold --export-format binstl -D 'part="wheel_flange_coupon"' \
  -o "$mesh" "$here/p240d-wheel-flange-coupon.scad"
bash "$root/check-stl-printability.sh" "$mesh" 1
python3 "$here/p240d-wheel-flange-gates.py" "$mesh"

"$openscad_bin" --backend=Manifold --render --projection=o \
  --imgsize=1200,900 --colorscheme=Tomorrow \
  --camera=105,-125,105,0,0,6 -D 'part="wheel_flange_coupon"' \
  -o "$renders/p240d_wheel_flange_coupon.png" \
  "$here/p240d-wheel-flange-coupon.scad"

echo "P2-106d wheel-flange coupon PASS; coupon only is authorized to print."
