#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$here/print-coupons"
mkdir -p "$out"

for part in wheel_interface_coupon d5065_face_shaft_coupon; do
  mesh="$out/${part}.stl"
  "$openscad_bin" --backend=Manifold -D "part=\"$part\"" \
    -o "$mesh" "$here/p240-datums-coupons.scad"
  bash "$here/../check-stl-printability.sh" "$mesh" 1
done

echo "P2-106b P2-40 interface coupons export PASS"
