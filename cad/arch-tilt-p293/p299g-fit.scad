// Exact-solid fit checks for the active P2-99g interfaces.
use <p299g-sensor-beam.scad>
use <p293d-arch-candidate.scad>
use <p299e-oak-bracket.scad>

check = "mast_caps";

module both_mast_caps() {
  p293d_mast_cap();
  mirror([0,1,0]) p293d_mast_cap();
}

if (check == "mast_caps") intersection() {
  p299g_sensor_beam();
  both_mast_caps();
}
else if (check == "oak_bracket") intersection() {
  p299g_sensor_beam();
  p299e_oak_bracket();
}
else if (check == "assembly") {
  p299g_sensor_beam();
  both_mast_caps();
  p299e_oak_bracket();
}

