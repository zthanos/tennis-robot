// P2-99g unified sensor beam. Active datum/source; no archive or CONTEXT ONLY imports.
// Installed envelope: X378..402, Y-138..138, Z344..364 mm.
// Print exports are already flat and rotated 45 degrees for a 256x256 bed.

beam_length = 276;
beam_width = 24;
beam_height = 20;
beam_center = [390, 0, 354];
m4_clearance = 4.6;
house_xz = [[-9,-7], [9,-7], [9,-2], [0,7], [-9,-2]];

assert(beam_length == 276 && beam_width == 24 && beam_height == 20);

// Polygon lies in local X/Z; extrusion is along local Y.
module p299g_house_slice(y, thickness=0.04) {
  translate([0, y, 0]) rotate([90, 0, 0])
    linear_extrude(height=thickness, center=true, convexity=4)
      polygon(points=house_xz);
}

// A support-free hollow interval. Each end closes over 14 mm at >=45 degrees;
// the tiny apex lies on the cavity floor, so no horizontal internal roof exists.
module p299g_house_void(y0, y1, taper=14) {
  assert(y1-y0 >= 2*taper);
  union() {
    hull() {
      p299g_house_slice(y0+taper);
      p299g_house_slice(y1-taper);
    }
    hull() {
      translate([0, y0, -7]) cube([0.04,0.04,0.04], center=true);
      p299g_house_slice(y0+taper);
    }
    hull() {
      p299g_house_slice(y1-taper);
      translate([0, y1, -7]) cube([0.04,0.04,0.04], center=true);
    }
  }
}

// Blind end socket for the frozen 17x13 mast-cap spigot. The long central
// cavity stops before this socket. Once inserted, the real spigot is the
// compression insert beneath the Y+-128 clamp screw.
module p299g_end_socket(side=1) {
  translate([0, side*127, 0]) rotate([90,0,0])
    scale([9,7,1]) cylinder(d=2, h=22.1, center=true, $fn=64);
}

module p299g_sensor_beam_local() {
  difference() {
    cube([beam_width, beam_length, beam_height], center=true);

    // Independent voids leave 20 mm fully solid OAK clamp blocks at
    // Y=-45..-25 and Y=25..45. All closures taper over 14 mm.
    p299g_house_void(-108, -45);
    p299g_house_void(-25,  25);
    p299g_house_void( 45, 108);

    // The two required end sockets are separated from the central voids by
    // solid 8 mm bulkheads at |Y|=108..116.
    p299g_end_socket(-1);
    p299g_end_socket(1);

    // Frozen mast-cap vertical axes.
    for (y=[-128,128])
      translate([0,y,0]) cylinder(d=m4_clearance, h=beam_height+4,
                                  center=true, $fn=32);
    // Frozen P2-99e-b horizontal axes. The complete 20 mm Y-zone around each
    // bore is solid, so bolt preload cannot crush a 3 mm hollow wall.
    for (y=[-35,35])
      translate([0,y,0]) rotate([0,90,0])
        cylinder(d=m4_clearance, h=beam_width+4, center=true, $fn=32);
  }
}

module p299g_sensor_beam() {
  translate(beam_center) p299g_sensor_beam_local();
}

// One 50 mm positive-Y end: full central section, 14 mm closure, 8 mm
// bulkhead, blind oval socket and the Y128 M4. This is printed and fitted first.
module p299g_end_coupon_local() {
  translate([0,-113,0]) intersection() {
    p299g_sensor_beam_local();
    translate([0,113,0]) cube([40,50,30], center=true);
  }
}

module p299g_sensor_beam_print() {
  rotate([0,0,45]) translate([0,0,beam_height/2]) p299g_sensor_beam_local();
}

module p299g_end_coupon_print() {
  rotate([0,0,45]) translate([0,0,beam_height/2]) p299g_end_coupon_local();
}

part = "assembly";
if (part == "assembly") p299g_sensor_beam();
else if (part == "sensor_beam") p299g_sensor_beam_print();
else if (part == "p299g_end_coupon") p299g_end_coupon_print();

