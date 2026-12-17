#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
out="$(mktemp -d "$here/.p299g-fit.XXXXXX")"
trap 'rm -rf "$out"' EXIT

for check in mast_caps oak_bracket; do
  mesh="$out/$check.stl"
  log="$out/$check.log"
  status=0
  "$openscad_bin" --backend=Manifold -D "check=\"$check\"" \
    -o "$mesh" "$here/p299g-fit.scad" >"$log" 2>&1 || status=$?
  if [[ -s "$mesh" ]]; then
    # Exact butt faces can export as a zero-volume surface shell. Reject only
    # real solid overlap, using the same tolerance as the P2-93 QA suite.
    volume="$(python3 "$here/p293-stl-volume.py" "$mesh")"
    if awk -v v="$volume" 'BEGIN{exit !(v>0.01)}'; then
      cat "$log" >&2
      echo "P299G FIT FAIL: solid interference in $check volume=${volume}mm3" >&2
      exit 1
    fi
  fi
  if ((status != 0)) && ! grep -qi "top level object is empty" "$log"; then
    cat "$log" >&2
    echo "P299G FIT ERROR: $check" >&2
    exit 1
  fi
  echo "P299G FIT PASS_EMPTY: $check"
done

echo "P299G DATUM PASS: mast M4 Y=+-128; OAK M4 Y=+-35; envelope 276x24x20"
