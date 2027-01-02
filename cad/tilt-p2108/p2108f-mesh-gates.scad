// P2-108f mesh gate selectors. QA only: never a manufacturing export.
use <p2108f-frame.scad>
use <p2108f-motion.scad>
use <p2108e-real-wheel-bench.scad>
use <../arch-tilt-p293/p293d-arch-candidate.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>
use <../modular-test-chassis/modular-chassis-v3.scad>

body="";
probe="";
angle=0;
$fn=36;
P=[387,0,51.837363636];

module mg_moving(a=angle){p108f_moving(a)children();}
module mg_annulus_z(p,z){mg_moving()translate([p[0],p[1],z-.5])difference(){cylinder(r=5,h=1);cylinder(r=2.3,h=1.2);}}
module mg_annulus_y(side,x,z){
  mg_moving()translate([x,side*234,z])rotate([90,0,0])difference(){cylinder(r=5,h=1,center=true);cylinder(r=2.3,h=1.2,center=true);}
}
module mg_standoff_probe(side,x,z){mg_annulus_z([x,side*210],z);}
module mg_pin_bearing_probe(side=1,arm=false){
  yy=side*(arm?24:18.15);
  hh=arm?4:6.7;
  p108f_screw_pose(0,p108f_gp(0))translate([0,yy,0])rotate([90,0,0])
    difference(){
      cylinder(d=8,h=hh,center=true);
      cylinder(d=4.3,h=hh+1,center=true);
    }
}
module mg_basket(){
  hull(){
    translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);
    translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);
  }
}

module mg_drive_wheel(side){$fn=180;translate([300,side*297,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);}
module mg_drive_motor_envelope(side){
  $fn=96;
  mirror([0,side<0?1:0,0]){
    p265_front_fit0403_envelope();
    // User measurement 2026-11-12: the flange reaches X277, 3 mm further back.
    translate([277,219,52])cube([3.01,21,49]);
    translate([277,200,52])cube([3.01,40,2]);
  }
}
module mg_drive_motor_d35(side){$fn=96;translate([300,side*204.5,85])rotate([90,0,0])cylinder(d=35,h=71,center=true);}

module mg_body(name,a=angle){
  if(name=="arch")p293g_arch_assembly();
  else if(name=="basket")mg_basket();
  else if(name=="console_inboard")p108f_console_inboard();
  else if(name=="console_outboard")p108f_console_outboard();
  else if(name=="cassette_L")p108f_fixed_cassette(-1);
  else if(name=="cassette_R")p108f_fixed_cassette(1);
  else if(name=="cassette_L_fit_gauge")p108f_cassette_L_fit_gauge(); // stands in for cassette_L: not in the manifest
  else if(name=="as5600_mount")mg_moving(a)translate([0,-224.5,110])rotate([-90,0,0])p108f_as5600_mount();
  else if(name=="as5600_board")mg_moving(a)translate([0,-222.1,110])rotate([-90,0,0])p108e_as5600_board();
  else if(name=="bearing_L")translate([P[0],-227.5,P[2]])rotate([90,0,0])p108f_608();
  else if(name=="bearing_R")translate([P[0],227.5,P[2]])rotate([90,0,0])p108f_608();
  else if(name=="bearing_retainer_L")p108f_bearing_retainer(-1);
  else if(name=="bearing_retainer_R")p108f_bearing_retainer(1);
  else if(name=="retainer_screws_L")p108f_bearing_retainer_screws(-1);
  else if(name=="retainer_screws_R")p108f_bearing_retainer_screws(1);
  else if(name=="bearing_seat_coupon")p108f_bearing_seat_coupon(); // print coupon: not in the manifest
  else if(name=="cradle")p108f_screw_pose(a)p108f_cradle();
  else if(name=="kfl08")p108f_screw_pose(a)p108f_kfl08();
  else if(name=="kfl_screw_plus")p108f_screw_pose(a)p108f_kfl_screw(1);
  else if(name=="kfl_screw_minus")p108f_screw_pose(a)p108f_kfl_screw(-1);
  else if(name=="low_switch_screw")p108f_low_switch_screw();
  else if(name=="low_switch_screw_b")p108f_low_switch_screw_b();
  else if(name=="low_switch_terminals")p108f_low_switch_terminals();
  else if(name=="cheek_deck_screw_20")mg_moving(a)p108f_cheek_deck_screw(20);
  else if(name=="cheek_deck_screw_145")mg_moving(a)p108f_cheek_deck_screw(145);
  else if(name=="fit0186")p108f_screw_pose(a)p108f_fit0186();
  else if(name=="cassette_bolt_80")p108f_cassette_bolt(80);
  else if(name=="cassette_bolt_114")p108f_cassette_bolt(114);
  else if(name=="console_bolts")p108f_console_bolts();
  else if(name=="motor_screws")p108f_screw_pose(a)p108f_motor_screws();
  else if(name=="tr8_rod")p108f_screw_pose(a)p108f_tr8();
  else if(name=="pulleys_belt")p108f_screw_pose(a)p108f_pulleys_belt();
  else if(name=="nut_arm")mg_moving(a)p108f_nut_arm();
  else if(name=="nut_trunnion")p108f_screw_pose(a,p108f_gp(a))p108f_nut_trunnion();
  else if(name=="g14")p108f_screw_pose(a,p108f_gp(a))p108f_g14();
  else if(name=="shaft_L")p108f_m8_bolt_washer(-1);
  else if(name=="shaft_R")p108f_m8_bolt_washer(1);
  else if(name=="pivot_spacer_L")p108f_m8_spacer(-1);
  else if(name=="pivot_spacer_R")p108f_m8_spacer(1);
  else if(name=="pivot_nut_L")p108f_m8_nyloc(-1);
  else if(name=="pivot_nut_R")p108f_m8_nyloc(1);
  else if(name=="trunnion_pin_sensor")p108f_screw_pose(a,p108f_gp(a))p108f_trunnion_pin(1);
  else if(name=="trunnion_pin_plain")p108f_screw_pose(a,p108f_gp(a))p108f_trunnion_pin(-1);
  else if(name=="trunnion_nut_sensor")p108f_screw_pose(a,p108f_gp(a))p108f_trunnion_nut(1);
  else if(name=="trunnion_nut_plain")p108f_screw_pose(a,p108f_gp(a))p108f_trunnion_nut(-1);
  else if(name=="cap_nut")p108f_screw_pose(a,p108f_gp(a))translate([0,31.8,0])rotate([-90,0,0])p108f_cap_nut();
  else if(name=="pin_nyloc")p108f_screw_pose(a,p108f_gp(a))p108f_pin_nyloc();
  else if(name=="magnet_cap")p108f_screw_pose(a,p108f_gp(a))translate([0,31.8,0])rotate([-90,0,0])p108f_magnet_cap();
  else if(name=="magnet")p108f_screw_pose(a,p108f_gp(a))translate([0,37.8,0])rotate([90,0,0])cylinder(d=4,h=2,center=true);
  else if(name=="limit_pin_L")p108f_limit_pin(-1,a);
  else if(name=="limit_pin_R")p108f_limit_pin(1,a);
  else if(name=="microswitch_body_low")p108f_microswitch_body(-1);
  else if(name=="microswitch_body_high")p108f_microswitch_body(1);
  else if(name=="microswitch_lever_low")p108f_microswitch_lever(-1,a);
  else if(name=="microswitch_lever_high")p108f_microswitch_lever(1,a);
  // Context envelopes participate in the same moving/fixed pair gate.
  else if(name=="a1_L")mg_moving(a)translate([0,-207,0])cube([40,20,40],center=true);
  else if(name=="a1_R")mg_moving(a)translate([0,207,0])cube([40,20,40],center=true);
  // Real front drive train, stage 3d: tyre D170 x 83, FIT0403 envelope with the
  // measured flange strip and cable path, measured D35 x 71 motor, chassis.
  else if(name=="drive_wheel_L")mg_drive_wheel(-1);
  else if(name=="drive_wheel_R")mg_drive_wheel(1);
  else if(name=="drive_motor_env_L")mg_drive_motor_envelope(-1);
  else if(name=="drive_motor_env_R")mg_drive_motor_envelope(1);
  else if(name=="drive_motor_d35_L")mg_drive_motor_d35(-1);
  else if(name=="drive_motor_d35_R")mg_drive_motor_d35(1);
  else if(name=="chassis")frame_assembly();
  else if(name=="upper_deck_L")mg_moving(a)translate([0,0,52])mirror([0,1,0])p108f_upper_deck_half(-1);
  else if(name=="upper_deck_R")mg_moving(a)translate([0,0,52])p108f_upper_deck_half(1);
  else if(name=="lower_pocket_L")mg_moving(a)translate([0,0,-14])mirror([0,1,0])p108f_lower_pocket_half();
  else if(name=="lower_pocket_R")mg_moving(a)translate([0,0,-14])p108f_lower_pocket_half();
  else if(name=="guide_L")mg_moving(a)p108f_guide(-1);
  else if(name=="guide_R")mg_moving(a)p108f_guide(1);
  else if(name=="cheek_L")mg_moving(a)translate([0,-244,0])rotate([-90,0,0])mirror([0,1,0])p108f_cheek(-1);
  else if(name=="cheek_R")mg_moving(a)translate([0,244,0])rotate([90,0,0])p108f_cheek(1);
  else if(name=="upper_bridge")mg_moving(a)translate([0,0,60])p108f_upper_bridge();
  // A1 only.  Bearings, M10 stacks and spacers are separate purchased
  // bodies in the assembly and must never be duplicated into this mesh.
  else if(name=="wheel_L")mg_moving(a)translate([55,-129,0])cylinder(d=200,h=50,center=true);
  else if(name=="wheel_R")mg_moving(a)translate([55,129,0])cylinder(d=200,h=50,center=true);
  else assert(false,str("unknown mesh-gate body: ",name));
}

module mg_probe(name){
  if(name=="nut_m13_167")mg_annulus_z([-13,-167],60);
  else if(name=="nut_m13_193")mg_annulus_z([-13,-193],60);
  else if(name=="nut_p13_167")mg_annulus_z([13,-167],60);
  else if(name=="nut_p13_193")mg_annulus_z([13,-193],60);
  else if(name=="cheek_L_90_low")mg_annulus_y(-1,90,-2);
  else if(name=="cheek_L_110_low")mg_annulus_y(-1,110,-2);
  else if(name=="cheek_R_90_low")mg_annulus_y(1,90,-2);
  else if(name=="cheek_R_110_low")mg_annulus_y(1,110,-2);
  else if(name=="cheek_L_20_upper")mg_annulus_y(-1,20,56);
  else if(name=="cheek_L_145_upper")mg_annulus_y(-1,145,56);
  else if(name=="cheek_R_20_upper")mg_annulus_y(1,20,56);
  else if(name=="cheek_R_145_upper")mg_annulus_y(1,145,56);
  else if(name=="pin_trunnion_sensor")mg_pin_bearing_probe(1,false);
  else if(name=="pin_trunnion_plain")mg_pin_bearing_probe(-1,false);
  else if(name=="pin_arm_sensor")mg_pin_bearing_probe(1,true);
  else if(name=="pin_arm_plain")mg_pin_bearing_probe(-1,true);
  // Fixed lever poses of the low switch at its current slot position.
  else if(name=="low_lever_click")p108f_low_switch_lever(13.5+p108f_sw_shift());
  else if(name=="low_lever_pressed")p108f_low_switch_lever(11.9);
  else assert(false,str("unknown mesh-gate probe: ",name));
}

if(body!="")mg_body(body,angle);
else if(probe!="")mg_probe(probe);
else assert(false,"set body or probe");
