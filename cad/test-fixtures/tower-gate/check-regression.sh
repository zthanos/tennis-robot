#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cad_root="$(cd "$here/../.." && pwd)"
fixture="$here/ramp_entry_launcher_pusher_v2a_failed.stl"
output="$(mktemp)"
trap 'rm -f "$output"' EXIT

if python3 "$cad_root/check-stl-towers.py" "$fixture" >"$output" 2>&1; then
  cat "$output" >&2
  printf 'REGRESSION FAIL: historical pusher v2a was accepted\n' >&2
  exit 1
fi

cat "$output"
grep -q 'TOWER_STABILITY FAIL' "$output"
printf 'REGRESSION PASS: historical pusher v2a remains rejected\n'
