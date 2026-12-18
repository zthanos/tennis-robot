#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/.." && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/print-coupons"
renders="$root/../docs/mechanism/p2-108b-renders"
mkdir -p "$out" "$renders"

python3 "$here/p2108b-kinematics.py" >/dev/null
python3 "$here/p2108b-clearance.py" >/dev/null

for name in arch_pin_interface_coupon pivot_trunnion_coupon stop_fixed_coupon stop_striker_coupon; do
  "$openscad_bin" --backend=Manifold -D "part=\"$name\"" \
    -o "$out/${name}.stl" "$here/p2108b-bench.scad"
  bash "$root/check-stl-printability.sh" "$out/${name}.stl" 1
done

for a in -3 0 15 20; do
  label="m${a#-}"
  [[ "$a" == -* ]] || label="p$a"
  "$openscad_bin" --backend=Manifold --render --projection=o --imgsize=1200,900 \
    --colorscheme=Tomorrow --camera=180,-1600,350,180,0,170 \
    -D 'part="assembly"' -D "angle=$a" \
    -o "$renders/p2108b_${label}_side.png" "$here/p2108b-bench.scad"
  "$openscad_bin" --backend=Manifold --render --projection=o --imgsize=1200,900 \
    --colorscheme=Tomorrow --camera=1050,-1550,950,150,0,170 \
    -D 'part="assembly"' -D "angle=$a" \
    -o "$renders/p2108b_${label}_threequarter.png" "$here/p2108b-bench.scad"
done

echo "P2-108b coupon stage PASS; full load-bearing parts remain unreleased."
