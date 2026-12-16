#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
scad_file="$root_dir/stackable-box-p297.scad"
out_dir="$root_dir/print-stack"
qa_dir="$(mktemp -d "$root_dir/.p297g-qa.XXXXXX")"
openscad_bin="${OPENSCAD_BIN:-/snap/bin/openscad-nightly}"
printability="$root_dir/../check-stl-printability.sh"

trap 'rm -rf "$qa_dir"' EXIT
mkdir -p "$out_dir"

parts=(
  p297g_logic_box
  p297g_mega_pi_tray
  p297g_pi_clamp_bar
  p297g_perf_pcb_tray
  p297g_rail_corner_coupon
)

for part_name in "${parts[@]}"; do
  "$openscad_bin" --hardwarnings --backend=manifold \
    -o "$out_dir/${part_name}.stl" \
    -D "part=\"${part_name}\"" -D 'show_ghosts=false' "$scad_file"
  expected=1
  [[ "$part_name" == "p297g_rail_corner_coupon" ]] && expected=2
  bash "$printability" "$out_dir/${part_name}.stl" "$expected"
done

for qa_part in \
  p297g_sweep_obstacles_lower p297g_sweep_volume_lower \
  p297g_sweep_obstacles_upper p297g_sweep_volume_upper; do
  "$openscad_bin" --hardwarnings --backend=manifold \
    -o "$qa_dir/${qa_part}.stl" \
    -D "part=\"${qa_part}\"" -D 'show_ghosts=false' "$scad_file"
done

uv run --with manifold3d --with trimesh --with numpy --with scipy \
  python "$root_dir/check-p297g-insertion-sweep.py" \
  --lower-obstacles "$qa_dir/p297g_sweep_obstacles_lower.stl" \
  --lower-sweep "$qa_dir/p297g_sweep_volume_lower.stl" \
  --upper-obstacles "$qa_dir/p297g_sweep_obstacles_upper.stl" \
  --upper-sweep "$qa_dir/p297g_sweep_volume_upper.stl"

echo "P2-97g-b: exported five STL files; lower tray uses two copies of p297g_pi_clamp_bar.stl."
