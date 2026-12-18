#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/print-coupons-p240c"
renders="$root/../docs/mechanism/p2-106c-renders"
mkdir -p "$out" "$renders"

for part in wheel_flange_coupon dshaft_clamp_coupon; do
  mesh="$out/p240c_${part}.stl"
  "$openscad_bin" --backend=Manifold -D "part=\"$part\"" \
    -o "$mesh" "$here/p240c-wheel-adapter-fit.scad"
  bash "$root/check-stl-printability.sh" "$mesh" 1
done

"$openscad_bin" --backend=Manifold --render --projection=o \
  --imgsize=1200,800 --colorscheme=Tomorrow \
  --camera=145,-180,145,30,0,10 -D 'part="preview"' \
  -o "$renders/p240c_adapter_fit_coupons.png" \
  "$here/p240c-wheel-adapter-fit.scad"

echo "P2-106c adapter fit coupons PASS; no rotating adapter released."
