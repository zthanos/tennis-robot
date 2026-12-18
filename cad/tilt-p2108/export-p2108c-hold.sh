#!/usr/bin/env bash
# Export and gate P2-108c review meshes. HOLD: does not authorize printing.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
openscad="${OPENSCAD_BIN:-openscad}"
out="$here/stl-p2108c-hold"
mkdir -p "$out"
if (($#)); then
  parts=("$@")
else
  parts=(cassette_plate_L cassette_plate_R arch_spacer pivot_half_L pivot_half_R
    dummy_side_arm ballast_beam ballast_cradle nut_carriage actuator_trunnion
    fit0186_clamp stop_fixed_low stop_fixed_high stop_striker switch_mount
    as5600_mount magnet_cap)
fi
for name in "${parts[@]}"; do
  mesh="$out/p2108c_$name.stl"
  "$openscad" -q -o "$mesh" -D "part=\"$name\"" "$here/p2108c-bench.scad"
  bash "$root/cad/check-stl-printability.sh" "$mesh"
done
python3 "$here/p2108b-kinematics.py" >/dev/null
python3 "$here/p2108c-clearance.py" >/dev/null
printf 'P2-108c HOLD export PASS: %s gated meshes; do not print before review.\n' "${#parts[@]}"
