#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# The real failed print remains the fail-closed control.
bash "$here/test-fixtures/tower-gate/check-regression.sh"

# These released meshes were physically printable but exposed raster-tangent,
# plate-anchorage and build-orientation false positives in the old rule.
meshes=(
  "$here/arch-tilt-p293/print-arch/foot_L.stl"
  "$here/arch-tilt-p293/print-arch/foot_R.stl"
  "$here/arch-tilt-p293/print-arch/mast_cap_L.stl"
  "$here/arch-tilt-p293/print-arch/mast_cap_R.stl"
  "$here/rear-pod/print-stack/p299_panel_collar.stl"
  "$here/rear-pod/print-stack/p299_c1_pedestal.stl"
)

for mesh in "${meshes[@]}"; do
  python3 "$here/check-stl-towers.py" "$mesh"
done

printf 'TOWER REGRESSION PASS: failed pusher rejected; six released meshes accepted\n'
