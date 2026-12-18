#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad="${OPENSCAD_BIN:-openscad}"
out="$here/.p2108d-clearance"
mkdir -p "$out"
for context in chassis ski; do
  "$openscad" -q -o "$out/$context.stl" -D "context=\"$context\"" "$here/p2108d-clearance-context.scad"
done
python3 "$here/p2108d-mesh-clearance.py" "$out/chassis.stl" "$out/ski.stl"
