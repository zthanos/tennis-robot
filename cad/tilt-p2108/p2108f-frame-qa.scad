// Geometry-only QA selectors for P2-108f Stage 1.2.
use <p2108f-frame.scad>
use <p2108f-motion.scad>

part="printed_frame";
angle=0;
$fn=36;

module q_decks(a=angle){p108f_moving(a)for(s=[-1,1]){
  translate([0,0,52])if(s>0)p108f_upper_deck_half(s);else mirror([0,1,0])p108f_upper_deck_half(s);
  translate([0,0,-14])if(s>0)p108f_lower_pocket_half();else mirror([0,1,0])p108f_lower_pocket_half();
}}
module q_guides(a=angle){p108f_moving(a)for(s=[-1,1])p108f_guide(s);}
module q_cheeks(a=angle){p108f_moving(a)for(s=[-1,1])translate([0,s*244,0])rotate([s*90,0,0])if(s>0)p108f_cheek(s);else mirror([0,1,0])p108f_cheek(s);}
module q_bridge(a=angle){p108f_moving(a)translate([0,0,60])p108f_upper_bridge();}
module q_standoffs(a=angle){p108f_moving(a)for(s=[-1,1],x=[-27,137])translate([x,s*210,10])p108f_frame_standoff();}
module q_printed_frame(a=angle){q_decks(a);q_guides(a);q_cheeks(a);q_bridge(a);q_standoffs(a);}
module q_wheels(a=angle){p108f_moving(a)for(s=[-1,1])p108f_static_wheel(s);}

module q_ball_center(a=angle,d=66){
  nip=p108f_gp(a,[55,0,0]);
  hull(){translate([696,0,33])sphere(d=d);translate(nip)sphere(d=d);}
  hull(){translate(nip)sphere(d=d);translate([310,0,110])sphere(d=d);}
  hull(){translate([310,0,110])sphere(d=d);translate([132,0,141])sphere(d=d);}
}
function q_touch(side=1,front=true)=
  let(L=sqrt(194*194+130*130),k=36.7/L,q=front?[309,side*175]:[115,side*45])
  [q[0]+130*k, q[1]-side*194*k, 0];
module q_ball_side(a=angle,side=1){
  ep0=p108f_gp(a,q_touch(side,true));tp0=p108f_gp(a,q_touch(side,false));nose0=p108f_gp(a,[105,0,0]);nip=p108f_gp(a,[55,0,0]);
  ep=[ep0[0],ep0[1],33]; tp=[tp0[0],tp0[1],(33+nip[2])/2]; nose=[nose0[0],nose0[1],(.25*33+.75*nip[2])];
  hull(){translate(ep)sphere(d=66);translate(tp)sphere(d=66);}
  hull(){translate(tp)sphere(d=66);translate(nose)sphere(d=66);}
  hull(){translate(nose)sphere(d=66);translate(nip)sphere(d=66);}
}
module q_ball_launch(a=angle){
  p108f_moving(a){
    hull(){translate([-45,0,0])sphere(d=68.6);translate([55,0,0])sphere(d=68.6);}
    hull(){translate([55,0,0])sphere(d=68.6);translate([350,0,0])sphere(d=68.6);}
  }
}

module q_collision(a,b){intersection(){children(a);children(b);}}

if(part=="printed_frame")q_printed_frame(angle);
else if(part=="wheels")q_wheels(angle);
else if(part=="collision_frame_motion")intersection(){q_printed_frame(angle);p108f_motion_assembly(angle);}
else if(part=="collision_frame_wheels")intersection(){q_printed_frame(angle);q_wheels(angle);}
else if(part=="collision_ball_center")intersection(){q_printed_frame(angle);q_ball_center(angle);}
else if(part=="collision_ball_left")intersection(){q_printed_frame(angle);q_ball_side(angle,-1);}
else if(part=="collision_ball_right")intersection(){q_printed_frame(angle);q_ball_side(angle,1);}
else if(part=="collision_ball_launch")intersection(){q_printed_frame(angle);q_ball_launch(angle);}
else if(part=="collision_guides_wheels")intersection(){q_guides(angle);q_wheels(angle);}
else if(part=="collision_decks_wheels")intersection(){q_decks(angle);q_wheels(angle);}
else if(part=="collision_cheeks_wheels")intersection(){q_cheeks(angle);q_wheels(angle);}
else if(part=="collision_decks_guides")intersection(){q_decks(angle);q_guides(angle);}
else if(part=="collision_decks_cheeks")intersection(){q_decks(angle);q_cheeks(angle);}
else if(part=="collision_decks_bridge")intersection(){q_decks(angle);q_bridge(angle);}
else if(part=="collision_decks_standoffs")intersection(){q_decks(angle);q_standoffs(angle);}
else assert(false,str("unknown frame QA selector: ",part));
