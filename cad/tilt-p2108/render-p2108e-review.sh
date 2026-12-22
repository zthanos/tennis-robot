#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
openscad="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
mech_out="$root/docs/mechanism/p2-108e-renders"
robot_out="$root/docs/mechanism/p2-108e-full-robot-renders"
mkdir -p "$mech_out" "$robot_out"

for spec in m3:-3 0:0 p20:20; do
  label="${spec%%:*}"; a="${spec##*:}"
  "$openscad" --backend=Manifold --render --imgsize=1400,1000 --colorscheme=Tomorrow \
    --camera=470,-650,310,430,0,105 -D "angle=$a" -D 'part="assembly"' \
    -o "$mech_out/p2108e_${label}_three-quarter.png" "$here/p2108e-real-wheel-bench.scad"
  "$openscad" --backend=Manifold --render --imgsize=1400,1000 --colorscheme=Tomorrow \
    --camera=430,-720,110,430,0,105 -D "angle=$a" -D 'part="assembly"' \
    -o "$mech_out/p2108e_${label}_side.png" "$here/p2108e-real-wheel-bench.scad"
done

"$openscad" --backend=Manifold --render --imgsize=1500,1050 --colorscheme=Tomorrow \
  --camera=470,-720,360,430,0,100 -D 'angle=0' -D 'explode=1' -D 'part="assembly"' \
  -o "$mech_out/p2108e_exploded.png" "$here/p2108e-real-wheel-bench.scad"

for spec in m3:-3 0:0 p20:20; do
  label="${spec%%:*}"; a="${spec##*:}"
  for view in side top three-quarter front; do
    case "$view" in
      side) cam='700,-900,250,120,0,190' ;;
      top) cam='80,-1,1250,80,0,150' ;;
      three-quarter) cam='720,-820,620,80,0,170' ;;
      front) cam='1050,0,240,80,0,180' ;;
    esac
    "$openscad" --backend=Manifold --render --imgsize=1600,1100 --colorscheme=Tomorrow \
      --camera="$cam" -D "angle=$a" \
      -o "$robot_out/p2108e_full_${label}_${view}.png" "$here/p2108e-full-robot-scene.scad"
  done
done

"$openscad" --backend=Manifold --render --projection=o \
  --imgsize=1800,1200 --colorscheme=Tomorrow \
  --camera=420,-1,1300,420,0,120 -D 'angle=0' \
  -D 'show_basket_envelope=false' -D 'show_labels=true' \
  -o "$robot_out/p2108e_ball_path_top.png" "$here/p2108e-full-robot-scene.scad"

echo "P2-108e mechanism and full-robot review renders: $mech_out ; $robot_out"
