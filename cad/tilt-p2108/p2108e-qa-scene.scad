// Selectable installed solids for exhaustive P2-108e pair checking.
use <p2108e-real-wheel-bench.scad>
use <p2108d-real-wheel-bench.scad>
use <../modular-test-chassis/modular-chassis-v3.scad>
use <../modular-test-chassis/p253-transition-active.scad>
use <../modular-test-chassis/shared-flywheel-p273-bolted-ski.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>
use <../rear-pod/stackable-box-p297.scad>
use <../body-panels/body-panels-f-rear-v2.scad>

qa_body="upper_decks";
check_angle=0;
$fn=40;

module q_moving(){p108e_moving(check_angle)children();}
module q_wheel_parts(kind){
  q_moving()for(side=[-1,1]){
    if(kind=="wheel")translate([55,side*129,0])cylinder(d=200,h=50,center=true);
    else if(kind=="flange")translate([55,side*129,25])p108e_static_wheel_flange();
    else if(kind=="spider")translate([55,side*129,47.8])rotate([180,0,0])p108e_adapter_spider();
    else if(kind=="clamp")translate([55,side*129,42.8])p108d_short_dclamp();
    else if(kind=="motor")translate([55,side*129,125])rotate([180,0,0])p108d_d5065_dummy();
  }
}
module q_deck(upper=true){q_moving()for(side=[-1,1])
  translate([-25,0,upper?52:-35])if(side>0)p108e_deck_half(upper,side);else mirror([0,1,0])p108e_deck_half(upper,side);}
module q_standoffs(){q_moving()for(x=[-15,155],y=[-210,210])translate([x,y,-27])rotate([0,-90,0])p108e_frame_standoff();}
module q_cheeks(){q_moving(){translate([0,244,0])rotate([90,0,0])p108e_cheek(1);translate([0,-244,0])rotate([-90,0,0])mirror([0,1,0])p108e_cheek(-1);}}
module q_guides(){q_moving()p108e_guides();}
module q_actuator_local(kind){
  if(kind=="carrier")translate([0,0,-22])p108e_actuator_carrier();
  else if(kind=="kfl")p108e_kfl08_model();
  else if(kind=="thrust")p108e_thrust_stack();
  else if(kind=="tr8")translate([0,0,-30])cylinder(d=8,h=200);
  else if(kind=="pulley_tr8")translate([0,0,2])p108e_gt2_pulley(8);
  else if(kind=="pulley_motor")translate([60,0,2])p108e_gt2_pulley(6);
  else if(kind=="belt")translate([0,0,7])p108e_gt2_belt();
  else if(kind=="fit0186")translate([60,0,-12])p108d_fit0186_model();
  else if(kind=="nut")translate([0,0,norm(p108e_mv(check_angle,[0,-180,110])-[260,-180,220])])p108e_tr8_nut_model();
  else if(kind=="guard")translate([0,0,1])p108e_belt_guard();
  else if(kind=="switch")translate([30,35,24])p108e_switch_model();
}
module q_actuator(kind){p108e_actuator_transform(check_angle)q_actuator_local(kind);}
module q_encoder_fixed(){
  for(x=[379,395],z=[43.837,59.837])p108e_yboss([x,253.4,z],5,0.8);
  translate([387,254.6,51.837])rotate([90,0,0])p108e_as5600_board();
}
module q_encoder_magnet(){q_moving()translate([0,245.8,0])rotate([-90,0,0])p108e_magnet_cap();}
module q_stops(){p108e_stops();}

module q_ctx_drive(){color([.05,.05,.06])for(x=[-65,300],y=[-297,297])translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);}
module q_ctx_basket(){hull(){translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);}}

if(qa_body=="upper_decks")q_deck(true);
else if(qa_body=="lower_decks")q_deck(false);
else if(qa_body=="standoffs")q_standoffs();
else if(qa_body=="nut_arm")q_moving()p108e_nut_arm();
else if(qa_body=="cheeks")q_cheeks();
else if(qa_body=="guides")q_guides();
else if(qa_body=="ball_sweep")p108e_ball_sweep(check_angle);
else if(qa_body=="wheels")q_wheel_parts("wheel");
else if(qa_body=="flanges")q_wheel_parts("flange");
else if(qa_body=="spiders")q_wheel_parts("spider");
else if(qa_body=="clamps")q_wheel_parts("clamp");
else if(qa_body=="flywheel_motors")q_wheel_parts("motor");
else if(qa_body=="cassette")p108e_fixed_cassette();
else if(qa_body=="encoder_fixed")q_encoder_fixed();
else if(qa_body=="encoder_magnet")q_encoder_magnet();
else if(qa_body=="stops")q_stops();
else if(qa_body=="actuator_carrier")q_actuator("carrier");
else if(qa_body=="kfl08")q_actuator("kfl");
else if(qa_body=="thrust_stack")q_actuator("thrust");
else if(qa_body=="tr8")q_actuator("tr8");
else if(qa_body=="pulley_tr8")q_actuator("pulley_tr8");
else if(qa_body=="pulley_motor")q_actuator("pulley_motor");
else if(qa_body=="belt")q_actuator("belt");
else if(qa_body=="fit0186")q_actuator("fit0186");
else if(qa_body=="g14_nut")q_actuator("nut");
else if(qa_body=="belt_guard")q_actuator("guard");
else if(qa_body=="microswitch")q_actuator("switch");
else if(qa_body=="ctx_chassis")frame_assembly();
else if(qa_body=="ctx_drive")q_ctx_drive();
else if(qa_body=="ctx_ski")p273_ski_mount_assembly();
else if(qa_body=="ctx_arch")p293g_arch_assembly();
else if(qa_body=="ctx_rear_pod")p297_assembly(true);
else if(qa_body=="ctx_rear_panels_f")assembly_scene(false,false);
else if(qa_body=="ctx_basket_p2105a")q_ctx_basket();
else assert(false,str("unknown qa_body ",qa_body));
