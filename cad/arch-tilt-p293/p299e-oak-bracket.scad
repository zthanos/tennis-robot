// P2-99e-b: OAK-D-Lite FF bracket from the P2-93 upper beam, position B.
// Replaces p293d_oak_mount (50 deg plate at X450). Reuses the existing two
// M4 X-axis bores of the beam at [*, +-35, 354] (pads butt at X402) - no new
// hole in the chassis or the arch. Through-bolt M4 x 40 from behind the beam
// into a captive nut in each pad (project rule: load-path M4 = bolt + nut). Back plate perpendicular to the optical
// axis takes the camera's two rear M4 (75 mm) through +/-2.5 mm longitudinal
// slots. M4x14 gives 5 mm engagement after the 6 mm plate and 3 mm air gap,
// below the official 6.5 mm thread depth.
// Stiffness: per side one solid triangular web from the pad to the upper and
// lower plate nodes (9 mm thick, depth = full plate height at the plate),
// tapered inward in plan; the beam ties the pads, the plate ties the webs.
// Print: plate face on the bed, struts vertical (export pose below).
include <p299e-oak-lite.scad>

m4d = 4.6;
plate_t = 6;
plate_w = 96;            // along camera Y
plate_z = [-22, 12];     // camera-local Z range (lens axis at 0)
strut = 9;               // square strut section, mm
strut_y = 32;            // plate landing stays outside the USB-C cable corridor
pad_c = [406, 35, 354];  // existing beam bore axis (p293d xhole), +-Y
pad = [12, 16, 20];      // pad block: contact face on the beam front X402
pad_x = 402 + 12 / 2;    // pad centre X

fin_air_gap = 3.0;       // open airflow behind fins; two discrete Ø12 spacers
function plate_x() = -oak_size[0] - fin_air_gap - plate_t;

module camera_slot(s, d=m4d, h=200, center=true) {
  oak_frame() translate([0, s * oak_m4_y, -oak_m4_below_axis])
    hull() for (dy = [-oak_m4_slot_adjust, oak_m4_slot_adjust])
      translate([0, dy, 0]) rotate([0, 90, 0]) cylinder(d=d, h=h, center=center, $fn=24);
}

module p299e_plate() {
  oak_frame() difference() {
    translate([plate_x(), -plate_w / 2, plate_z[0]])
      cube([plate_t, plate_w, plate_z[1] - plate_z[0]]);
    for (s = [-1, 1]) camera_slot(s);
    oak_usb_c_keepout(pad=2);
  }
}

module plate_node(s, z) {   // strut foot on the plate back face (camera frame)
  oak_frame() translate([plate_x() - strut / 2, s * strut_y, z]) cube(strut, center=true);
}

// Pad centre in the camera frame (inverse of oak_frame()).
function pad_cam(s) = let(dx = pad_x - oak_lens[0], dz = pad_c[2] - oak_lens[2], p = oak_pitch_deg)
  [dx * cos(p) - dz * sin(p), s * pad_c[1], dx * sin(p) + dz * cos(p)];

// Pad block hulled to a print-frame-aligned foot 16 mm toward the plate, so
// the 25 deg tilted pad does not start printing from a hanging corner.
module pad_block(s) {
  hull() {
    translate([pad_x, s * pad_c[1], pad_c[2]]) cube(pad, center=true);
    oak_frame() translate(pad_cam(s) + [16, 0, 0]) cube([2, pad[1], pad[2]], center=true);
  }
}

module pad_node(s) { translate([pad_x, s * pad_c[1], pad_c[2]]) cube(strut, center=true); }

// Thin transverse diaphragm at camera-local Z=5: ties the two tall webs on
// every print layer so neither is a free-standing tower. It also resists yaw
// without closing the 3 mm cooling gap or the lower USB-C corridor.
module p299e_cross_diaphragm() {
  oak_frame() hull() {
    for (s = [-1, 1]) {
      translate([plate_x() + plate_t / 2, s * strut_y, 5]) cube([plate_t, strut, 3], center=true);
      translate(pad_cam(s)) cube([strut, strut, 3], center=true);
    }
  }
}

module p299e_oak_bracket() {
  difference() {
    union() {
      p299e_plate();
      p299e_cross_diaphragm();
      for (s = [-1, 1]) {
        pad_block(s);
        // one solid triangular web per side: pad + upper + lower plate node
        hull() { pad_block(s); plate_node(s, plate_z[1] - strut / 2); plate_node(s, plate_z[0] + strut / 2); }
      }
    }
    for (s = [-1, 1]) {
      // M4 x 40 from behind the beam (X~378): bore through beam side and pad,
      // blind at X416 so it does not break out of the tilted web.
      translate([396, s * pad_c[1], pad_c[2]])
        rotate([0, 90, 0]) cylinder(d=m4d, h=40, center=true, $fn=24);
      // captive M4 nut (AF7 + 0.3) at X409. The pocket is swept along the
      // print-vertical direction (camera -X) out through the pad face that
      // butts on the beam, so it has vertical walls in the print pose; the
      // nut drops in before the pad is bolted to the beam.
      hull() for (t = [0, 30])
        translate([409, s * pad_c[1], pad_c[2]])
          translate(t * [-cos(oak_pitch_deg), 0, sin(oak_pitch_deg)]) rotate([0, 90, 0])
            cylinder(d=(7 + 0.3) / cos(30), h=3.6, center=true, $fn=6);
    }
    for (s = [-1, 1]) camera_slot(s);
    p299e_tool_access();
    // Neither the camera nor the USB-C plug/cable corridor may meet the bracket.
    oak_lite_envelope();
    oak_usb_c_keepout(pad=2);
  }
}

// Hex-key (L) access follows the complete +/-2.5 mm slot travel.
// (A 70 mm straight screwdriver path is NOT available: the struts converge
// to the pads at Y+-35 and cross it.)
module p299e_tool_access() {
  oak_frame() for (s = [-1, 1])
    translate([plate_x() - 25, s * oak_m4_y, -oak_m4_below_axis])
      hull() for (dy = [-oak_m4_slot_adjust, oak_m4_slot_adjust])
        translate([0, dy, 0]) rotate([0, 90, 0]) cylinder(d=10, h=25, $fn=24);
}

part = "assembly";
if (part == "assembly") p299e_oak_bracket();
else if (part == "qa_tool") intersection() { p299e_oak_bracket(); p299e_tool_access(); }
// print pose: plate back face on the bed, webs up
else if (part == "p299e_oak_bracket")
  rotate([0, 90, 0]) translate(-[plate_x() + plate_t, 0, 0])
    rotate([0, -oak_pitch_deg, 0]) translate(-oak_lens) p299e_oak_bracket();
