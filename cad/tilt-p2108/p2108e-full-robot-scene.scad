// P2-108e full-robot review scene.  Render-only; no manufacturing export.
// Current released/active context plus the P2-108e HOLD moving module.
use <../modular-test-chassis/modular-chassis-v3.scad>
use <../modular-test-chassis/p253-transition-active.scad>
use <../modular-test-chassis/p271-basket-interface-active.scad>
use <../modular-test-chassis/shared-flywheel-p273-bolted-ski.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>
use <../rear-pod/stackable-box-p297.scad>
use <../body-panels/body-panels-f-rear-v2.scad>
use <p2108e-real-wheel-bench.scad>

angle=0;
show_basket_envelope=true;
show_ball_path=true;
show_labels=false;
$fn=48;

module p108e_drive_wheels(){
  // Current P2-78 drive package: user-measured D170x83 envelopes.
  color([.055,.06,.065])for(x=[-65,300],y=[-297,297])
    translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);
}

module p2105a_basket_envelope(){
  // P2-105a reserved basket envelope; translucent context, not a solid part.
  color([.20,.72,.34,.14])hull(){
    translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);
    translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);
  }
}

module p108e_top_dimensions(){
  // Review-only overlay above every robot solid; visible in the dedicated
  // orthographic top render and never exported as manufacturing geometry.
  color([1,.88,.08])translate([0,0,450])linear_extrude(1){
    translate([696,-172.5])square([3,345]);
    for(y=[-172.5,172.5])translate([684,y-2])square([24,4]);
    translate([680,-12])text("capture 345 mm",size=16,halign="right");
    translate([442,-29])square([3,58]);
    for(y=[-29,29])translate([430,y-2])square([24,4]);
    translate([455,-8])text("bare nip 58 mm",size=14,halign="left");
    translate([250,35])text("ball sweep D66",size=16,halign="center");
  }
}

module p108e_full_robot(a=angle){
  color([.28,.30,.33])frame_assembly();                 // P2-78
  p108e_drive_wheels();
  color([.08,.62,.82])p273_ski_mount_assembly();        // ski R75
  color([.10,.42,.86])p293g_arch_assembly();            // P2-93 + 99g + 99e-b/OAK
  color([.92,.63,.14])p297_assembly(true);              // rear pod, 97g, 99b, 99f/C1
  assembly_scene(false,false);                          // rear panels F
  if(show_basket_envelope)p2105a_basket_envelope();     // P2-105a envelope
  p108e_module(a,0);
  if(show_ball_path)p108e_ball_sweep(a);
  if(show_labels)p108e_top_dimensions();
}

p108e_full_robot(angle);
