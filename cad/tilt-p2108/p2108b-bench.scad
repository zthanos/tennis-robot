// P2-108b — no-purchase tilt bench and interface coupons.
// Standalone active source: deliberately no use/include, archive or CONTEXT ONLY.
// Units mm. Full assembly is a planning preview; only coupon parts are released.

part = "assembly";
angle = 0;
$fn = 48;

// Frozen physical interfaces confirmed 2026-12-18 (P2-93g/P2-97b feet).
pivot = [387,0,51.837];
arch_pin_x = 258;
arch_pin_z = [80,114];
arch_knee_y = 221.6;
arch_pin_d = 4.6;

// Existing 200 mm Tr8: compact bench stack, not the final robot stack.
fixed_anchor = [260,-180,220];
moving_anchor_local = [0,-180,110];
tr8_length = 200;
tr8_rear_allowance = 35;
tr8_nut_runout = 18;

dummy_mass_kg = 1.90;
dummy_com_local = [-174.8,0,105.5];
stop_radius = 90;
gas_y = 170; // moved inboard from the rejected historical mirrored Y205 line

function moving_point(a,p) =
  [pivot[0]+p[0]*cos(a)-p[2]*sin(a),
   p[1],
   pivot[2]+p[0]*sin(a)+p[2]*cos(a)];
function vsub(a,b) = [for(i=[0:2]) a[i]-b[i]];
function vlen(v) = sqrt(v*v);
function unit(v) = v/vlen(v);
function tr8_axis(a) = unit(vsub(moving_point(a,moving_anchor_local),fixed_anchor));

module yh(p,d=4.6,l=40) {
  translate(p) rotate([90,0,0]) cylinder(d=d,h=l,center=true);
}
module moving_pose(a) {
  translate(pivot) rotate([0,-a,0]) children();
}
module capsule(a,b,d=8) {
  hull() {
    translate(a) sphere(d=d);
    translate(b) sphere(d=d);
  }
}

// Context only inside this standalone file: analytical envelope of the frozen
// foot/knee, not copied manufacturing geometry and never exported as a part.
module frozen_arch_context() {
  color([0.16,0.18,0.22,0.52]) for(side=[-1,1]) {
    translate([240,side*155,60]) cube([58,36,36],center=true);
    translate([258,side*arch_knee_y,96]) cube([26,36.8,56],center=true);
    // Visible knee load line; the coupon uses only the two exact pin axes.
    capsule([258,side*arch_knee_y,105],
            [390,side*arch_knee_y,245],20);
    for(z=arch_pin_z) color("silver") yh([arch_pin_x,side*arch_knee_y,z],4,44);
  }
}

module basket_p2105a_envelope() {
  // User-frozen P2-105a envelope: rear X-120 and front X225 sections.
  color([0.45,0.70,0.90,0.18]) hull() {
    translate([-120,0,(126+375)/2]) cube([1,344,375-126],center=true);
    translate([225,0,(99.5+250)/2]) cube([1,250,250-99.5],center=true);
  }
}

module drive_wheel_envelopes() {
  color([0.08,0.08,0.09,0.20])
    for(x=[-65,300],y=[-297,297])
      translate([x,y,85]) rotate([90,0,0])
        cylinder(d=170,h=83,center=true);
}

// Planning preview of a two-sided cassette. The final load-bearing plates are
// not exported before the arch-pin and pivot coupons pass physical fit.
module fixed_cassette_preview() {
  color([0.20,0.45,0.75]) for(side=[-1,1]) {
    sy = side*202;
    hull() {
      yh([arch_pin_x,sy,arch_pin_z[0]],24,8);
      yh([arch_pin_x,sy,arch_pin_z[1]],24,8);
      yh([pivot[0],side*180,pivot[2]],28,8);
    }
    for(z=arch_pin_z) yh([arch_pin_x,sy,z],arch_pin_d,12);
    yh([pivot[0],side*180,pivot[2]],arch_pin_d,12);
    // Spacers reach the existing pin stack; no hole is added to the arch.
    for(z=arch_pin_z)
      capsule([arch_pin_x,sy,z],[arch_pin_x,side*207.3,z],12);
  }
}

module dummy_frame_preview(a=angle) {
  moving_pose(a) {
    color([0.85,0.48,0.12]) {
      capsule([0,-170,0],[0,170,0],16);
      for(y=[-110,110])
        capsule([0,y,0],[-205,y,105],14);
      capsule([-205,-110,105],[-205,110,105],14);
      // Positive-retention cages: two strap windows per side.
      for(y=[-80,80])
        translate([-175,y,105]) cube([82,42,12],center=true);
    }
    // Water/bolt bags are ballast envelopes, not printed solids.
    color([0.25,0.65,0.95,0.55]) for(y=[-80,80])
      translate([-175,y,135]) cylinder(d=68,h=120,center=true);
    color("white") translate(dummy_com_local) sphere(d=12);
    // Moving actuator anchor and local M4 trunnion.
    color("gold") translate(moving_anchor_local)
      rotate([90,0,0]) cylinder(d=18,h=28,center=true);
  }
}

module actuator_preview(a=angle) {
  n = moving_point(a,moving_anchor_local);
  u = tr8_axis(a);
  normal = [-u[2],0,u[0]];
  // Inboard motor: the rejected outboard Y-255 pose left only 2.3 mm to
  // the frozen arch knee at +20 degrees.  Y-160 balances basket/knee gaps.
  motor_offset = normal*33.17+[0,20,0];
  screw_start = fixed_anchor-u*tr8_rear_allowance;
  screw_end = fixed_anchor+u*(tr8_length-tr8_rear_allowance);
  color("silver") capsule(screw_start,screw_end,8);
  color([0.25,0.25,0.28])
    capsule(fixed_anchor+motor_offset-u*20,
            fixed_anchor+motor_offset+u*67,37);
  color([0.18,0.38,0.58])
    capsule(fixed_anchor-u*17.5,fixed_anchor-u*17.5,48);
  color([0.75,0.60,0.12]) capsule(n-u*8,n+u*8,22);
}

module stop_preview(a=angle) {
  // Preview only: two tangential stop stations at -3 and +20 deg, radius 90.
  // Contact load for the final 12.41 N.m case is 138 N at this radius.
  moving_pose(a) color([0.90,0.25,0.15])
    translate([stop_radius,178,0]) cube([18,12,24],center=true);
  color([0.30,0.65,0.30]) for(sa=[-3,20])
    moving_pose(sa) translate([stop_radius+11,178,0])
      cube([8,20,34],center=true);
}

module switch_preview(a=angle) {
  // Microswitches trigger about one degree before each hard stop and carry no
  // stop load. Their levers are shown as yellow envelopes only.
  color("yellow") for(sa=[-2,19])
    moving_pose(sa) translate([stop_radius+20,168,0]) cube([20,10,7],center=true);
}

module as5600_preview(a=angle) {
  color([0.1,0.55,0.2]) translate([pivot[0],-187,pivot[2]])
    rotate([90,0,0]) cube([23,23,3],center=true);
  moving_pose(a) color("magenta") translate([0,-183,0])
    rotate([90,0,0]) cylinder(d=6,h=3,center=true);
}

module gas_strut_keepout_preview(a=angle) {
  // Future-only 45-50 N option. Y170 fits between basket and frozen knee;
  // it is not present in the no-purchase bench and no anchor is released.
  bg = [260,gas_y,220];
  ng = moving_point(a,[0,gas_y,110]);
  color([0.70,0.35,0.75,0.30]) capsule(bg,ng,24);
}

// Coupon 1: verifies the existing 34 mm foot/knee pin pitch and available
// outboard stack. It is a gauge, not part of the final cassette.
module arch_pin_interface_coupon() {
  difference() {
    hull() for(z=[0,34]) translate([0,z,0]) cylinder(d=18,h=4);
    for(z=[0,34]) translate([0,z,-1]) cylinder(d=arch_pin_d,h=6);
  }
}

// Coupon 2: local M4 pivot/trunnion fit. The small tab provides a torque arm
// for hand testing without pretending to be the load-bearing cassette.
module pivot_trunnion_coupon() {
  difference() {
    union() {
      cylinder(d=22,h=8);
      translate([14,0,4]) cube([24,16,8],center=true);
    }
    translate([0,0,-1]) cylinder(d=arch_pin_d,h=10);
  }
}

// Coupons 3/4: separate 45-degree stop faces. The final stop is sized and
// proof-tested at 12.41 N.m; these parts validate contact/print direction only.
module stop_fixed_coupon() {
  difference() {
    union() {
      translate([0,0,2]) cube([38,24,4],center=true);
      // 45-degree contact transition with a 10 mm flat crown: no knife edge.
      hull() {
        translate([0,0,5]) cube([20,20,2],center=true);
        translate([5,0,15]) cube([10,20,2],center=true);
      }
    }
    for(x=[-13,13]) translate([x,0,-1]) cylinder(d=arch_pin_d,h=7);
  }
}
module stop_striker_coupon() {
  difference() {
    union() {
      translate([0,0,2]) cube([38,24,4],center=true);
      hull() {
        translate([0,0,5]) cube([20,20,2],center=true);
        translate([-5,0,15]) cube([10,20,2],center=true);
      }
    }
    for(x=[-13,13]) translate([x,0,-1]) cylinder(d=arch_pin_d,h=7);
  }
}

module assembly_preview() {
  basket_p2105a_envelope();
  drive_wheel_envelopes();
  frozen_arch_context();
  fixed_cassette_preview();
  dummy_frame_preview(angle);
  actuator_preview(angle);
  stop_preview(angle);
  switch_preview(angle);
  as5600_preview(angle);
  gas_strut_keepout_preview(angle);
}

if(part=="arch_pin_interface_coupon") arch_pin_interface_coupon();
else if(part=="pivot_trunnion_coupon") pivot_trunnion_coupon();
else if(part=="stop_fixed_coupon") stop_fixed_coupon();
else if(part=="stop_striker_coupon") stop_striker_coupon();
else if(part=="assembly") assembly_preview();
else assert(false,str("unknown P2-108b part: ",part));
