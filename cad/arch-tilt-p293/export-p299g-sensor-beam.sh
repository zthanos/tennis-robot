#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/print-arch"
mkdir -p "$out"

for spec in "p299g_end_coupon:p299g_end_coupon.stl" "sensor_beam:sensor_beam.stl"; do
  part="${spec%%:*}"
  name="${spec##*:}"
  "$openscad_bin" --backend=Manifold -D "part=\"$part\"" \
    -o "$out/$name" "$here/p299g-sensor-beam.scad"
  bash "$here/../check-stl-printability.sh" "$out/$name" 1
done

python3 "$here/check-p299g.py" \
  "$out/p299g_end_coupon.stl" "$out/sensor_beam.stl"
bash "$here/check-p299g-fit.sh"

