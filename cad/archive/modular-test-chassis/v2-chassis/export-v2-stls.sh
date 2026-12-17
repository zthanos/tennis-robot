#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
out="$here/stl-v2"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
src="$here/../../../modular-test-chassis/modular-chassis-v2.scad"
mkdir -p "$out"

parts=(
  straight_sleeve
  corner_left
  corner_right
  crossbar_half
  ramp_back_half
  ramp_back_sleeve
  front_connection_coupon
  motor_left
  motor_right
  front_motor_gamma_left
  front_motor_gamma_right
  rail_extension_left
  rail_extension_right
  electronics_tray_left
  electronics_tray_right
)

for part in "${parts[@]}"; do
  "$openscad_bin" -q \
    -D "part=\"$part\"" \
    -o "$out/$part.stl" \
    "$src"
done

"$openscad_bin" -q \
  --imgsize=1600,1000 \
  --viewall \
  --autocenter \
  -D 'part="assembly"' \
  -o "$here/modular-chassis-v2-assembly.png" \
  "$src"

echo "Exported ${#parts[@]} integration parts to $out"
