// Geometry-only QA selectors for P2-108f Stage 1.1.
use <p2108f-motion.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>

part="fixed_mechanism";
angle=0;
$fn=36;

module qa_arch(){p293g_arch_assembly();}
module qa_drive(){for(x=[-65,300],y=[-297,297])translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);}
module qa_basket(){hull(){translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);}}

module qa_fixed_mechanism(){
  p108f_console_inboard();p108f_console_outboard();
  for(s=[-1,1])p108f_fixed_cassette(s);
  translate([387,211.0,51.837363636])rotate([-90,0,0])p108f_as5600_mount();
}
module qa_actuator_moving(a=angle){
  p108f_screw_pose(a){p108f_cradle();p108f_kfl08();p108f_fit0186();p108f_tr8();p108f_pulleys_belt();}
  p108f_moving(a)p108f_nut_arm();
  p108f_screw_pose(a,p108f_gp(a)){p108f_nut_trunnion();p108f_g14();}
}
module qa_cradle_only(a=angle){p108f_screw_pose(a)p108f_cradle();}
module qa_kfl_only(a=angle){p108f_screw_pose(a)p108f_kfl08();}
module qa_fit_only(a=angle){p108f_screw_pose(a)p108f_fit0186();}
module qa_rod_only(a=angle){p108f_screw_pose(a)p108f_tr8();}
module qa_nut_only(a=angle){p108f_moving(a)p108f_nut_arm();p108f_screw_pose(a,p108f_gp(a)){p108f_nut_trunnion();p108f_g14();}}
module qa_pivot_moving(a=angle){
  for(s=[-1,1])p108f_m8_shaft(s);
  p108f_moving(a)translate([0,214.5,0])rotate([-90,0,0])p108f_magnet_cap();
}
module qa_context(){qa_arch();qa_drive();qa_basket();}

if(part=="arch")qa_arch();
else if(part=="drive")qa_drive();
else if(part=="basket")qa_basket();
else if(part=="fixed_mechanism")qa_fixed_mechanism();
else if(part=="actuator_moving")qa_actuator_moving(angle);
else if(part=="pivot_moving")qa_pivot_moving(angle);
else if(part=="context")qa_context();
else if(part=="collision_actuator_arch")intersection(){qa_actuator_moving(angle);qa_arch();}
else if(part=="collision_actuator_drive")intersection(){qa_actuator_moving(angle);qa_drive();}
else if(part=="collision_actuator_basket")intersection(){qa_actuator_moving(angle);qa_basket();}
else if(part=="collision_actuator_fixed")intersection(){qa_actuator_moving(angle);qa_fixed_mechanism();}
else if(part=="collision_pivot_arch")intersection(){qa_pivot_moving(angle);qa_arch();}
else if(part=="collision_pivot_drive")intersection(){qa_pivot_moving(angle);qa_drive();}
else if(part=="collision_pivot_basket")intersection(){qa_pivot_moving(angle);qa_basket();}
else if(part=="debug_cradle_fixed")intersection(){qa_cradle_only(angle);qa_fixed_mechanism();}
else if(part=="debug_kfl_fixed")intersection(){qa_kfl_only(angle);qa_fixed_mechanism();}
else if(part=="debug_fit_fixed")intersection(){qa_fit_only(angle);qa_fixed_mechanism();}
else if(part=="debug_rod_fixed")intersection(){qa_rod_only(angle);qa_fixed_mechanism();}
else if(part=="debug_nut_fixed")intersection(){qa_nut_only(angle);qa_fixed_mechanism();}
else assert(false,str("unknown motion QA selector: ",part));
