// P2-108f Stage 1 full-robot review scene. No manufacturing export.
use <../modular-test-chassis/modular-chassis-v3.scad>
use <../modular-test-chassis/p253-transition-active.scad>
use <../modular-test-chassis/p271-basket-interface-active.scad>
use <../modular-test-chassis/shared-flywheel-p273-bolted-ski.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>
use <../rear-pod/stackable-box-p297.scad>
use <../body-panels/body-panels-f-rear-v2.scad>
use <p2108f-frame.scad>
use <p2108f-frame-qa.scad>

angle=0;
animate=false;
show_sides=true;
show_body=true;
show_basket=true;
show_ball_path=true;
ball_mode="collection"; // collection | launch
$fn=36;

function p108f_anim(t)=t<.5?-3+46*t:43-46*t;
scene_angle=animate?p108f_anim($t):angle;

module p108f_drive_wheels(){
  color([.055,.06,.065])for(x=[-65,300],y=[-297,297])
    translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);
}
module p108f_basket_envelope(){
  color([.20,.72,.34,.14])hull(){
    translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);
    translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);
  }
}
module p108f_ground(){color([.72,.72,.68,.22])translate([120,0,-2])cube([1250,850,4],center=true);}

module p108f_robot_context(body=true,basket=true){
  color([.28,.30,.33])frame_assembly();
  p108f_drive_wheels();
  color([.08,.62,.82])p273_ski_mount_assembly();
  color([.10,.42,.86])p293g_arch_assembly();
  color([.92,.63,.14])p297_assembly(true);
  if(body)assembly_scene(false,false);
  if(basket)p108f_basket_envelope();
}

module p108f_ball_overlay(a=scene_angle){
  if(ball_mode=="launch")color([.35,.95,.25,.25])q_ball_launch(a);
  else {
    color([.25,.95,.35,.23])q_ball_center(a);
    color([.15,.75,1,.20])q_ball_side(a,-1);
    color([1,.65,.10,.20])q_ball_side(a,1);
  }
}

module p108f_full_robot(a=scene_angle){
  p108f_ground();
  p108f_robot_context(show_body,show_basket);
  if(show_sides)p108f_stage1_assembly(a,0);
  else {p108f_motion_assembly(a);q_bridge(a);}
  if(show_ball_path)p108f_ball_overlay(a);
}

p108f_full_robot(scene_angle);
