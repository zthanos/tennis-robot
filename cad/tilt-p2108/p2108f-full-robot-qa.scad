// Full robot QA selectors for P2-108f Stage 1.3.
use <p2108f-full-robot-scene.scad>
use <p2108f-motion-qa.scad>
use <p2108f-frame-qa.scad>

part="context";
angle=0;
$fn=24;

module fq_context(){p108f_robot_context();}
module fq_physical_context(){p108f_robot_context(true,false);}
module fq_context_no_arch(){
  frame_assembly();p108f_drive_wheels();p273_ski_mount_assembly();p297_assembly(true);assembly_scene(false,false);p108f_basket_envelope();
}
module fq_moving(a=angle){q_printed_frame(a);q_wheels(a);qa_actuator_moving(a);qa_pivot_moving(a);}
module fq_actuator(a=angle){qa_actuator_moving(a);}
module fq_fixed(){qa_fixed_mechanism();}

if(part=="context")fq_context();
else if(part=="moving")fq_moving(angle);
else if(part=="actuator")fq_actuator(angle);
else if(part=="collision_moving_context")intersection(){fq_moving(angle);fq_context();}
else if(part=="collision_actuator_context")intersection(){fq_actuator(angle);fq_context();}
else if(part=="collision_fixed_nonarch")intersection(){fq_fixed();fq_context_no_arch();}
else if(part=="collision_ball_center_context")intersection(){q_ball_center(angle);fq_physical_context();}
else if(part=="collision_ball_left_context")intersection(){q_ball_side(angle,-1);fq_physical_context();}
else if(part=="collision_ball_right_context")intersection(){q_ball_side(angle,1);fq_physical_context();}
else if(part=="collision_ball_launch_context")intersection(){q_ball_launch(angle);fq_physical_context();}
else assert(false,str("unknown full-robot QA selector: ",part));
