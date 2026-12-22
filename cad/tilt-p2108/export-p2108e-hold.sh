#!/usr/bin/env bash
# Export and inventory-gate P2-108e review meshes. HOLD: these are deliberately
# not passed through print-release gates; no structural part is authorized.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
openscad="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/stl-p2108e-hold"
mkdir -p "$out"
if (($#)); then
  parts=("$@")
else
  parts=(deck_upper_L deck_upper_R deck_lower_L deck_lower_R
    frame_standoff guide_L guide_R nut_arm cheek_L cheek_R d5065_dummy static_wheel_flange
    adapter_spider short_dclamp motor_ballast_cage actuator_carrier belt_guard
    magnet_cap)
fi
for name in "${parts[@]}"; do
  mesh="$out/p2108e_$name.stl"
  "$openscad" --backend=Manifold --export-format binstl -q -o "$mesh" -D "part=\"$name\"" \
    "$here/p2108e-real-wheel-bench.scad"
done
python3 "$here/p2108e-hold-gates.py"
printf 'P2-108e HOLD export PASS: %s gated meshes; DO NOT PRINT STRUCTURAL PARTS.\n' "${#parts[@]}"
