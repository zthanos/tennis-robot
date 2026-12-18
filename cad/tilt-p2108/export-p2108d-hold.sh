#!/usr/bin/env bash
# Export and gate P2-108d review meshes. HOLD: no part is authorized to print.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
openscad="${OPENSCAD_BIN:-openscad}"
out="$here/stl-p2108d-hold"
mkdir -p "$out"
if (($#)); then
  parts=("$@")
else
  parts=(deck_upper_L deck_upper_R deck_lower_L deck_lower_R deck_joiner
    frame_standoff cheek_L cheek_R d5065_dummy static_wheel_flange
    adapter_spider short_dclamp motor_ballast_cage actuator_carrier belt_guard)
fi
for name in "${parts[@]}"; do
  mesh="$out/p2108d_$name.stl"
  "$openscad" -q -o "$mesh" -D "part=\"$name\"" "$here/p2108d-real-wheel-bench.scad"
  bash "$root/cad/check-stl-printability.sh" "$mesh"
done
python3 "$here/p2108d-stats.py" >/dev/null
python3 "$here/p2108d-clearance.py" >/dev/null
printf 'P2-108d HOLD export PASS: %s gated meshes; DO NOT PRINT.\n' "${#parts[@]}"
