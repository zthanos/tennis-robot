// P2-106c — historical failed A1 wheel / D5065 fit coupons only.
// PCD58/socket D39.4 are superseded by PCD62.4/socket D40.4 in
// p240-final-wheel-flange.scad. Retained only to reproduce the frozen coupon.
// NOT ROTATING HARDWARE.  Printed parts must never be spun with the wheel.

$fn = 96;
part = "preview";

wheel_pcd = 58;
wheel_bolt_clear_d = 6.6;       // M6 passage, fit-only
wheel_washer_seat_d = 13.0;     // nominal M6 washer/head envelope
wheel_washer_seat_depth = 3.0;
wheel_hub_od = 39.0;
wheel_hub_socket_d = 39.4;
wheel_hub_projection = 12.0;
wheel_hub_socket_depth = 12.8;
wheel_bore = 10.0;

d5065_shaft_d = 8.0;
d5065_fit_bore_d = 8.3;
d5065_flat_depth = 0.5;
d5065_fit_flat_x = 3.65;        // 0.15 mm clearance from nominal X=3.50
d5065_flat_length = 24.0;
d5065_engagement = 21.5;

assert(wheel_hub_socket_d > wheel_hub_od);
assert(wheel_hub_socket_depth >= wheel_hub_projection + 0.5);
assert(d5065_engagement <= d5065_flat_length);

module d_bore(d=8.3, flat_x=3.65, h=30) {
  intersection() {
    cylinder(d=d,h=h);
    translate([-d,-d,-0.1]) cube([d+flat_x,2*d,h+0.2]);
  }
}

// Wheel-side gauge.  The 39.4 mm sleeve surrounds the measured OD39 hub for
// 12.8 mm while the flange registers on the four-M6 face.  The centre remains
// open: the already-passed D9.8/bore10 datum is not reinterpreted here.
module p240c_wheel_flange_coupon() {
  face_t = 5;
  flange_d = 80;
  sleeve_od = 48;
  difference() {
    union() {
      cylinder(d=flange_d,h=face_t);
      translate([0,0,face_t])
        cylinder(d=sleeve_od,h=wheel_hub_socket_depth);
    }
    translate([0,0,-0.1])
      cylinder(d=wheel_hub_socket_d,h=face_t+wheel_hub_socket_depth+0.2);
    for (a=[0:90:270]) {
      translate([wheel_pcd/2*cos(a),wheel_pcd/2*sin(a),-0.1])
        cylinder(d=wheel_bolt_clear_d,h=face_t+0.2,$fn=48);
      translate([wheel_pcd/2*cos(a),wheel_pcd/2*sin(a),
                 face_t-wheel_washer_seat_depth])
        cylinder(d=wheel_washer_seat_d,
                 h=wheel_washer_seat_depth+0.2,$fn=48);
    }
  }
}

// Motor-side fit gauge.  The D profile, not a radial set screw, carries the
// nominal torque interface.  Two M4 pinch axes close the split for axial
// clamp testing; the 2 mm blind floor is an assembly end-stop.  A final part
// must be metal and re-toleranced on the delivered motor.
module p240c_dshaft_clamp_coupon() {
  body_h = d5065_engagement + 2;
  difference() {
    union() {
      cylinder(d=28,h=body_h);
      translate([9,0,body_h/2]) cube([18,32,body_h],center=true);
    }
    // Blind D-bore opens at the top and stops on a 2 mm floor.
    translate([0,0,2])
      d_bore(d5065_fit_bore_d,d5065_fit_flat_x,body_h+0.2);
    // Split exits from the D-flat side.
    translate([d5065_fit_flat_x-0.1,-0.7,1.9])
      cube([24,1.4,body_h+0.3]);
    // Two M4 clearance axes; washers + nyloc stay outside the coupon.
    for (z=[7.5,16.0])
      translate([11,0,z]) rotate([90,0,0])
        cylinder(d=4.6,h=40,center=true,$fn=32);
  }
}

if (part == "wheel_flange_coupon") p240c_wheel_flange_coupon();
else if (part == "dshaft_clamp_coupon") p240c_dshaft_clamp_coupon();
else if (part == "preview") {
  color([0.85,0.55,0.15]) p240c_wheel_flange_coupon();
  color([0.20,0.55,0.80]) translate([58,0,0])
    p240c_dshaft_clamp_coupon();
}
else assert(false,str("unknown P2-106c part: ",part));
