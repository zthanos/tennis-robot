// P2-106d — frozen physical-PASS fit coupon; do not derive final hole datums.
// Its radial slots measured the final PCD62.4 used by p240-final-wheel-flange.scad.
// Static fit gauge; it is not balanced or released for wheel rotation.
$fn=96;
part="wheel_flange_coupon";

hub_socket_d=40.4;
hub_socket_depth=12.8;
flange_t=5.0;
flange_d=82;
sleeve_od=49;
bolt_clear_d=6.6;
pcd_min=58;
pcd_max=62;
slot_radial_travel=(pcd_max-pcd_min)/2;

assert(hub_socket_d==40.4);
assert(pcd_min==58 && pcd_max==62);
assert(slot_radial_travel==2);

module radial_slot(a){
  rotate([0,0,a])hull()
    for(r=[pcd_min/2,pcd_max/2])translate([r,0,-1])cylinder(d=bolt_clear_d,h=flange_t+2,$fn=48);
}

module valve_side_marker_cut(){
  // Full-height 16 mm edge flat: printable orientation marker, no extra bore.
  // This flat indicates the side that must remain oriented away from valve.
  translate([-8,-43,-1])cube([16,5,flange_t+2]);
}

module p240d_wheel_flange_coupon(){
  difference(){
    union(){
      cylinder(d=flange_d,h=flange_t);
      translate([0,0,flange_t])cylinder(d=sleeve_od,h=hub_socket_depth);
    }
    translate([0,0,-1])cylinder(d=hub_socket_d,h=flange_t+hub_socket_depth+2);
    for(a=[0:90:270])radial_slot(a);
    valve_side_marker_cut();
  }
}

if(part=="wheel_flange_coupon")p240d_wheel_flange_coupon();
else assert(false,str("unknown P2-106d part: ",part));
