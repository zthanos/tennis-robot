// P2-106b historical/frozen coupons. PCD58 is superseded by the measured
// final P2-40 datum PCD62.4 in p240-final-wheel-flange.scad.
// Standalone source: deliberately no use/include from archive or CONTEXT ONLY.
// Units mm. These coupons validate interfaces; they are not rotating hardware.

wheel_pcd = 58;
wheel_hub_od = 39;
wheel_hub_projection = 12;
wheel_bore = 10;
wheel_mass_g = 754;

d5065_body_d = 50;
d5065_body_l = 65;
d5065_shaft_d = 8;
d5065_shaft_projection = 30;
d5065_flat_length = 24;
d5065_flat_depth = 0.5;
d5065_mount_pcd = 30;
d5065_mount_d = 4;
d5065_mass_budget_g = 450;

collection_exit = [132,0,141];
feed_throat = [225,0,140];
tilt_pivot = [387,0,51.837];

assert(wheel_pcd == 58 && wheel_hub_od == 39 && wheel_bore == 10);
assert(d5065_shaft_d == 8 && d5065_mount_pcd == 30 && d5065_mount_d == 4);

// One-body multifunction gauge:
// - D9.8 pilot checks the measured D10 wheel bore without forcing an FDM fit;
// - 4xD4.6 windows on PCD58 check the measured four-bolt pattern (bolt/thread
//   diameter is NOT frozen by this coupon);
// - open nominal 39.0 mm fork was interpreted physically as an OD gauge.
//   The 2026-12-18 fit established hub OD39, not an axial width.  P2-106c
//   replaces this ambiguous feature with a dedicated OD39.4 x 12.8 sleeve.
module p240_wheel_interface_coupon() {
  plate_t = 3;
  difference() {
    union() {
      translate([0,0,plate_t/2]) cylinder(d=72,h=plate_t,center=true,$fn=96);
      translate([54,0,plate_t/2]) cube([48,50,plate_t],center=true);
      // Positive bore pilot, used with the coupon turned over on the wheel.
      translate([0,0,plate_t]) cylinder(d=9.8,h=5,$fn=64);
    }
    for (a=[0:90:270])
      translate([wheel_pcd/2*cos(a),wheel_pcd/2*sin(a),-1])
        cylinder(d=4.6,h=plate_t+2,$fn=32);
    // Historical U-gauge: retained for reproducibility of the passed coupon.
    translate([62,0,plate_t/2]) cube([40,wheel_hub_od,plate_t+2],center=true);
  }
}

// Printed geometric stand-in for the unavailable D5065. Plate face is on the
// bed; the D8 shaft is vertical. The 0.5 mm flat starts 6 mm from the face and
// continues for the official 24 mm flat length to the shaft tip.
module p240_d5065_face_shaft_coupon() {
  plate_t = 4;
  difference() {
    union() {
      cylinder(d=d5065_body_d,h=plate_t,$fn=96);
      translate([0,0,plate_t]) cylinder(d=d5065_shaft_d,
                                        h=d5065_shaft_projection,$fn=64);
    }
    for (a=[0:90:270])
      translate([d5065_mount_pcd/2*cos(a),d5065_mount_pcd/2*sin(a),-1])
        cylinder(d=d5065_mount_d,h=plate_t+2,$fn=32);
    translate([d5065_shaft_d/2-d5065_flat_depth,-5,
               plate_t+d5065_shaft_projection-d5065_flat_length])
      cube([2,10,d5065_flat_length+1]);
  }
}

// Analysis-only datum preview. No printable frame or motor station is released.
module p240_datum_preview() {
  color("orange") translate(collection_exit) sphere(d=8,$fn=32);
  color("green") translate(feed_throat) sphere(d=8,$fn=32);
  color("steelblue") translate(tilt_pivot) rotate([90,0,0])
    cylinder(d=12,h=40,center=true,$fn=32);
}

part = "preview";
if (part == "wheel_interface_coupon") p240_wheel_interface_coupon();
else if (part == "d5065_face_shaft_coupon") p240_d5065_face_shaft_coupon();
else p240_datum_preview();
