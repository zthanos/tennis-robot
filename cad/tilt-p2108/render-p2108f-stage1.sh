#!/usr/bin/env bash
set -euo pipefail

OPENSCAD_BIN="${OPENSCAD_BIN:-openscad}"
root="$(cd "$(dirname "$0")/../.." && pwd)"
here="$root/cad/tilt-p2108"
out="$root/docs/mechanism/p2-108f-renders"
frames="$here/.p2108f-animation-frames"
mkdir -p "$out" "$frames"

for spec in m3:-3 0:0 p20:20; do
  label="${spec%%:*}"; angle="${spec##*:}"
  "$OPENSCAD_BIN" --render --projection=o --imgsize=1500,1000 --colorscheme=Tomorrow \
    --camera=760,-920,270,120,0,165 -D "angle=$angle" -D 'show_ball_path=false' \
    -o "$out/p2108f_full_${label}_side.png" "$here/p2108f-full-robot-scene.scad"
  "$OPENSCAD_BIN" --render --projection=o --imgsize=1400,950 --colorscheme=Tomorrow \
    --camera=610,-720,420,420,0,105 -D "angle=$angle" -D 'show_ball_path=false' \
    -o "$out/p2108f_mechanism_${label}_three-quarter.png" "$here/p2108f-frame.scad"
done

"$OPENSCAD_BIN" --render --projection=o --imgsize=1700,1100 --colorscheme=Tomorrow \
  --camera=420,-1,1250,420,0,100 -D 'angle=0' -D 'show_ball_path=true' \
  -D 'ball_mode="collection"' -D 'show_basket=false' \
  -o "$out/p2108f_ball_path_top.png" "$here/p2108f-full-robot-scene.scad"
"$OPENSCAD_BIN" --render --projection=o --imgsize=1500,1000 --colorscheme=Tomorrow \
  --camera=780,-850,620,80,0,175 -D 'angle=0' -D 'show_ball_path=false' \
  -o "$out/p2108f_full_0_three-quarter.png" "$here/p2108f-full-robot-scene.scad"
"$OPENSCAD_BIN" --render --projection=o --imgsize=1500,1000 --colorscheme=Tomorrow \
  --camera=1050,0,250,80,0,175 -D 'angle=0' -D 'show_ball_path=false' \
  -o "$out/p2108f_full_0_front.png" "$here/p2108f-full-robot-scene.scad"

rm -f "$frames"/p2108f_anim*.png
"$OPENSCAD_BIN" --render --projection=o --imgsize=960,640 --colorscheme=Tomorrow \
  --camera=760,-920,270,120,0,165 --animate 48 -D 'animate=true' \
  -D 'show_ball_path=false' -o "$frames/p2108f_anim.png" "$here/p2108f-full-robot-scene.scad"
magick -delay 6 -loop 0 "$frames"/p2108f_anim*.png "$out/p2108f_motion_side.gif"

echo "P2-108f Stage 1 renders: $out"
