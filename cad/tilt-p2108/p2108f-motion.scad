// P2-108f Stage 1.1 — real tilt motion, HOLD for user review.
// Geometry copied/adapted from the PARKED P2-93g study; this file never uses
// that source or its exporter. Existing printed P2-93/P2-78 parts are unchanged.
use <../arch-tilt-p293/p293d-arch-candidate.scad>
use <../arch-tilt-p293/p293g-tilt-candidate.scad>
use <p2108e-real-wheel-bench.scad>
use <p2108d-real-wheel-bench.scad>

part="assembly";
angle=0;
centres=60;
$fn=48;

P=[387,0,51.837363636];
B=[260,-180,220];
Nlocal=[0,-180,110];

function p108f_gp(a,p=Nlocal)=[P[0]+p[0]*cos(a)-p[2]*sin(a),p[1],P[2]+p[0]*sin(a)+p[2]*cos(a)];
function p108f_vlen(v)=sqrt(v*v);
function p108f_u(a)=let(d=p108f_gp(a)-B)d/p108f_vlen(d);
function p108f_n(a)=let(u=p108f_u(a))[-u[2],0,u[0]];
// FIT0186 as photographed 2026-12-23 (user: shaft tip 17 mm, far
// edge 25 mm = offset ~6.5; 7.0 kept nominal).  The body centre lies on the
// belt line, OUTSIDE the shaft, so an error in the offset only moves the belt
// centre distance.
motor_offset=7;
motor_d=37;
motor_len=78;
motor_ring_d=12;
motor_ring_h=3;
motor_shaft_len=17;
motor_pcd=31;
motor_dir=atan2(-5/6,sqrt(11)/6);
motor_c=[56.5,64];            // shaft-centre travel of the cradle slots
// The gate overrides the belt centre distance through $p108f_c.
function p108f_c()=is_undef($p108f_c)?centres:$p108f_c;
// Four used holes, as angles from the body centre; the two on the pulley side
// fall in the shaft opening and stay empty.
motor_holes=[-90,-30,30,90];
module p108f_motor_frame(c,z=-20){translate(p108f_dd(c)+[0,0,z])rotate([0,0,motor_dir])children();}
function p108f_dd(c)=[c*sqrt(11)/6,-c*5/6,0];
function p108f_rod_length(a)=p108f_vlen(p108f_gp(a)-B);
function p108f_rod_inclination(a)=atan2(abs(p108f_gp(a)[2]-B[2]),abs(p108f_gp(a)[0]-B[0]));

module p108f_moving(a){translate(P)rotate([0,-a,0])children();}
module p108f_yhole(p,d=4.6,l=100){translate(p)rotate([90,0,0])cylinder(d=d,h=l,center=true);}
module p108f_screw_pose(a,p=B){
  u=p108f_u(a); n=p108f_n(a);
  multmatrix([[n[0],0,u[0],p[0]],[0,-1,0,p[1]],[n[2],0,u[2],p[2]],[0,0,0,1]])children();
}

// Keyed two-piece saddle around the already printed P2-93 knee. Four M4
// clamp axes remain outside its solid: no arch drilling and no modified STL.
module p108f_knee_pocket(){
  rotate([90,0,0])linear_extrude(20.5,center=true)
    offset(delta=.25)projection(cut=false)rotate([-90,0,0])p293d_knee();
}
module p108f_saddle_half(s=1){
  intersection(){
    difference(){
      translate([275.5,0,146])cube([77,36.5,52],center=true);
      p108f_knee_pocket();
      for(p=[[242,131],[242,164],[304,128],[280,166]])p108f_yhole([p[0],0,p[1]]);
    }
    // 1.0 mm assembly split prevents the fork spine from entering the
    // opposite half while the four M4 axes provide the clamp preload.
    translate([275.5,s*50.5,146])cube([100,100,80],center=true);
  }
}

// The old Y-205 fork was disconnected after moving the actuator to Y-180.
// This continuous spine joins the saddle to both fork ears at B.
module p108f_fixed_fork(){
  difference(){
    union(){
      hull(){
        translate([260,-212,179])cube([24,20,34],center=true);
        translate([260,-180,179])cube([24,20,34],center=true);
      }
      translate([260,-180,193])cube([24,56.8,10],center=true);
      for(y=[-205,-155]){
        translate([260,y,205])cube([20,6,24],center=true);
        translate([260,y,220])rotate([90,0,0])cylinder(d=24,h=6,center=true);
      }
    }
    for(y=[-205,-155])p108f_yhole([260,y,220],4.6,8);
    for(y=[-206.4,-153.6])p108f_yhole([260,y,220],9.6,3.2);
    // 1 mm running relief for the KFL08 M5 nuts, which sweep past r 9.5..14
    // on the motor side of the pivot; 5 mm of ear remains.
    for(y=[-202.5,-157.5])intersection(){
      translate([260,y,220])rotate([90,0,0])difference(){cylinder(r=16,h=1,center=true);cylinder(r=8.5,h=2,center=true);}
      translate([240,y-2,205])cube([16.5,4,35]);
    }
  }
}
module p108f_console_inboard(){union(){translate([0,-221.6,0])p108f_saddle_half(1);p108f_fixed_fork();}}
module p108f_console_outboard(){
  difference(){
    translate([0,-221.6,0])p108f_saddle_half(-1);
    for(p=[[242,131],[242,164],[304,128],[280,166]])p108f_yhole([p[0],-238.6,p[1]],9.6,6); // seat Y-235.6, open to the outside
  }
}

// Cradle local axes: X=normal, Y=-world-Y, Z=Tr8 axis. The KFL08 uses the
// measured 36 mm mounting pitch/6 mm holes; FIT0186 slots give C=58..63 mm.
module p108f_cradle(){
  difference(){
    union(){
      hull(){
        // One flat underside at z=-24.6: print face and washer seat.
        translate([0,0,-21.1])cube([32,56,7],center=true);
        for(c=motor_c)p108f_motor_frame(c,-24.6)translate([motor_offset,0,0])cylinder(d=46,h=8);
      }
      for(v=[-18,18]){
        // Ears span |v| 14..21.75: 0.25 mm running clearance per side in the
        // 44 mm console fork.
        w=sign(v)*17.875;
        translate([26,w,6.7])cube([16,7.75,62.6],center=true);
        translate([18,w,0])cube([24,7.75,16],center=true);
        translate([0,w,0])rotate([90,0,0])cylinder(d=20,h=7.75,center=true);
      }
    }
    // Shaft/pulley bore; the KFL08 body recess above it is cut separately.
    translate([0,0,-42])cylinder(d=20.8,h=45);
    translate([0,0,-17.6])cylinder(d=27,h=20.1);
    // KFL08: M5x16 countersunk from below, sunk to z=-23.4 so the head stays
    // out of the belt; M5 nut on the flange.  The ear is relieved for the nut
    // (slides in along v) and the tip, keeping >4 mm to the M4 pivot bore.
    for(v=[-18,18])translate([0,v,0]){
      translate([0,0,-30])cylinder(d=5.5,h=23.1);
      translate([0,0,-30])cylinder(d=10.2,h=6.6);
      translate([0,0,-23.41])cylinder(d1=10.2,d2=5.2,h=2.5);
      translate([-5.2,-5.2,-13.6])cube([10.4,10.4,4.4]);
    }
    // Motor pocket down to the motor face; 4.6 mm floor stays below it.
    hull()for(c=motor_c)p108f_motor_frame(c)translate([motor_offset,0,0])cylinder(d=motor_d+.6,h=40);
    // Opening for ring and pulley (the 16 mm pulley passes with the motor).
    hull()for(c=motor_c)p108f_motor_frame(c,-40)cylinder(r=10.2,h=30);
    for(a=motor_holes)hull()for(c=motor_c)p108f_motor_frame(c,-40)
      translate([motor_offset+motor_pcd/2*cos(a),motor_pcd/2*sin(a),0])cylinder(d=3.4,h=30);
    for(v=[-18,18])p108f_yhole([0,v,0],4.6,12);
    // Exact purchased KFL08 envelope: coplanar seating is allowed, volume
    // interference is not.
    p108f_kfl08();
    // A 2.2 mm CAD offset preserves at least 2.0 mm on the tessellated mesh
    // around both pulleys and the belt, so the cradle cannot rub them.
    p108f_pulleys_belt_clearance(2.2);
  }
}

module p108f_nut_trunnion(){
  difference(){
    union(){
      translate([0,0,-6.1])cube([32,38,8],center=true);
      // 6.7 mm ears retain ordinary M4 nuts inserted during a print pause.
      for(s=[-1,1])translate([0,s*18.15,0])rotate([90,0,0])cylinder(d=14,h=6.7,center=true);
    }
    translate([0,0,-15])cylinder(d=10.6,h=30);
    for(a=[0:90:270])translate([8*cos(a),8*sin(a),-15])cylinder(d=3.6,h=20);
    // AF7.8 x3.4 pockets open at the outer faces; Ø4.3 is a running bore.
    for(s=[-1,1]){
      translate([0,s*19.8,0])rotate([90,0,0])cylinder(d=8.3,h=3.4,center=true,$fn=6);
      p108f_yhole([0,s*18.15,0],4.3,7.2);
    }
    // Continuous insertion/tool opening. It also permits >35 degrees of
    // relative nut rotation without the G14 flange touching the arm.
    p108f_yhole([0,0,0],9.0,30);
  }
}

// Stage-1 motion interface. The four lower M4 axes later bolt to the new
// upper deck; they do not touch a printed check-mark part.
module p108f_nut_arm(){
  difference(){
    union(){
      translate([-22,-202,60])cube([44,44,8]);
      // Two continuous side rails join the deck plate to both trunnion ears.
      // The central 28 mm channel remains open for Tr8/G14 at every angle.
      for(y=[-204,-156])hull(){
        // Foot down to the plate underside: 28x8 mm joint instead of 28x2.
        translate([-14,y-2,60])cube([28,4,10]);
        translate([0,y,101])rotate([90,0,0])cylinder(d=20,h=4,center=true);
      }
      for(y=[-204,-156]){
        translate([0,y,101])cube([24,4,18],center=true);
        translate([0,y,110])rotate([90,0,0])cylinder(d=20,h=4,center=true);
      }
      // Four long M3 bosses reach the PCB inner face (|Y|221.3). The board and the
      // separate outer clamp are therefore bolted directly to the nut arm.
      for(x=[-8,8],z=[102,118])
        translate([x,-213.6,z])rotate([90,0,0])cylinder(d=6,h=15.4,center=true);
    }
    for(x=[-13,13],y=[-193,-167])translate([x,y,59])cylinder(d=4.6,h=10);
    for(y=[-204,-156])p108f_yhole([0,y,110],4.6,6);
    // D2.5 pilots: an ordinary M3x12 machine screw cuts its own thread.
    for(x=[-8,8],z=[102,118])p108f_yhole([x,-213.3,z],2.5,17);
    // Stage-2 swept opening: Ø28 plus longer ends retain the G14 clearance
    // and give the Tr8 rod at least 1 mm at the +21 degree hard limit.
    hull(){
      translate([0,-180,76])rotate([90,0,0])cylinder(d=30,h=40,center=true);
      translate([0,-180,132])rotate([90,0,0])cylinder(d=30,h=40,center=true);
    }
    // At +21° the real Tr8 envelope passes the outer edge of the deck
    // plate; this open edge notch retains 1 mm radial running clearance.
    translate([22,-180,68])rotate([90,0,0])cylinder(d=12,h=40,center=true);
  }
}

// Stage-2 plate and compact switch brackets are fused to each cassette.
module p108f_fixed_pivot_pose(a=0){translate(P)rotate([0,-a,0])children();}
// Y+ switch, stage 3d: slid 28 mm up along the same cheek edge, clear of the
// front motor bracket.  Same cheek contact angle (+20.5).
high_sw_c=[-69.24,69.13];high_sw_a=110.5;
module p108f_arc_sweep(r=48,d=6.4,a0=148.5,a1=173.5,step=2.5,h=12){
  n=ceil((a1-a0)/step);
  for(i=[0:n-1])hull(){
    translate([r*cos(a0+i*step),0,r*sin(a0+i*step)])rotate([90,0,0])cylinder(d=d,h=h,center=true);
    translate([r*cos(min(a0+(i+1)*step,a1)),0,r*sin(min(a0+(i+1)*step,a1))])rotate([90,0,0])cylinder(d=d,h=h,center=true);
  }
}
module p108f_limit_plate_feature(side=1){
  // The slot-centre endpoints are inset 0.24 degree so a Ø6 pin contacts
  // the Ø6.4 cap exactly at -4/+21 while retaining running clearance inside.
  difference(){
    union(){
      p108f_arc_sweep(48,22,148.5,173.5,2.5,10);
      hull()for(r=[15,48])translate([r*cos(161),0,r*sin(161)])
        rotate([90,0,0])cylinder(d=22,h=10,center=true);
    }
    p108f_arc_sweep(48,6.4,148.74,173.26);
    // Chassis exclusion: no new material where X<332 and Z<54.
    translate([-200,-20,-200])cube([145,40,202.162636]);
  }
}
// ---- LOW switch: the user's real one (green 10(3)A 250VAC, bent lever, no
// roller).  Photo estimates +-1 mm, 2026-12-23.  Switch axes: origin at the body
// centre, u along the body towards the lever tip, w towards the lever side.
// In the local frame of p108f_low_switch_frame(): u=+x, w=-z.
// Stage 3d: the switch sits between the stop slot and the pivot, tip up and
// terminals down, flat on the inner face of the plate; its old place was inside
// the front drive motor.  The M6 pin still trips it at the same angle.
low_sw_body=[28,10.3,16];
low_sw_u=20.5;                // contact point on the bent tip
low_sw_w_free=15.1;
low_sw_w_click=13.5;          // unknown: designed mid-range, adjusted by the slots
low_sw_w_pressed=11.9;        // lever bottomed on the body
low_sw_elbow=[9,11.05];       // blade centre line at u=9, lever free
low_sw_hinge=[-10.5,8.6];
low_sw_tip_r=1.5;
low_sw_blade=[4,.5];          // width in Y, thickness
low_sw_adjust=1.5;            // slot half travel along w
low_sw_press=0;               // world X-Z direction in which the pin presses
low_sw_click_angle=-3.5;
low_sw_floor=223.0;           // |Y| seat of the body on the cassette
low_sw_yc=-(low_sw_floor-.05-low_sw_body[1]/2);
// Offset of the switch in its slots (+ = away from the pin); QA overrides it.
function p108f_sw_shift()=is_undef($p108f_sw_shift)?0:$p108f_sw_shift;
function p108f_pin_xz(a)=48*[cos(152.5+a),sin(152.5+a)];
function p108f_low_sw_c()=let(b=low_sw_press)p108f_pin_xz(low_sw_click_angle)
  +(3+low_sw_w_click)*[cos(b),sin(b)]-low_sw_u*[-sin(b),cos(b)];
// Pin centre in switch axes [u,w] at tilt angle a.
function p108f_pin_uw(a)=let(b=low_sw_press,d=p108f_pin_xz(a)-p108f_low_sw_c()-p108f_sw_shift()*[cos(b),sin(b)])
  [-d[0]*sin(b)+d[1]*cos(b),-d[0]*cos(b)-d[1]*sin(b)];
// Lever rotation (0 = free) that puts the contact point at height w.
low_sw_tip0=[low_sw_u,low_sw_w_free-low_sw_tip_r]-low_sw_hinge;
function p108f_lever_rot(w)=asin((w-low_sw_tip_r-low_sw_hinge[1])/norm(low_sw_tip0))-atan2(low_sw_tip0[1],low_sw_tip0[0]);
// Contact height imposed by the M6 pin on the whole elbow-tip blade, not only on
// its tip; the lever never rises above free nor sinks below its bottomed height
// (the gate then reports the overlap).
function p108f_lever_pin_gap(w,q)=let(r=p108f_lever_rot(w),
    e=low_sw_hinge+p108f_rot2(low_sw_elbow-low_sw_hinge,r),t=low_sw_hinge+p108f_rot2(low_sw_tip0,r))
  min([for(k=[0:.025:1])norm(q-e-k*(t-e))-low_sw_blade[1]/2-k*(low_sw_tip_r-low_sw_blade[1]/2)])-3;
function p108f_rot2(v,r)=[v[0]*cos(r)-v[1]*sin(r),v[0]*sin(r)+v[1]*cos(r)];
function p108f_lever_bisect(q,lo,hi,n)=n==0?lo:let(m=(lo+hi)/2)
  p108f_lever_pin_gap(m,q)>=0?p108f_lever_bisect(q,m,hi,n-1):p108f_lever_bisect(q,lo,m,n-1);
function p108f_lever_w(a)=let(q=p108f_pin_uw(a))
  p108f_lever_pin_gap(low_sw_w_free,q)>=0?low_sw_w_free:p108f_lever_bisect(q,low_sw_w_pressed,low_sw_w_free,14);

module p108f_switch_pose(side=1){ // Y+ high switch only
  translate([P[0]+high_sw_c[0],0,P[2]+high_sw_c[1]])rotate([0,-high_sw_a,0])children();
}
module p108f_low_switch_frame(){
  c=p108f_low_sw_c();b=low_sw_press;
  multmatrix([[-sin(b),0,cos(b),P[0]+c[0]],[0,1,0,0],[cos(b),0,sin(b),P[2]+c[1]],[0,0,0,1]])children();
}
// Same frame, moved with the switch along its adjustment slots.
module p108f_low_sw_pose(){p108f_low_switch_frame()translate([0,0,p108f_sw_shift()])children();}
module p108f_uw_box(u,w,y){translate([u[0],-y[1],-w[1]])cube([u[1]-u[0],y[1]-y[0],w[1]-w[0]]);}
module p108f_switch_pad_feature(side=1){
  // Y-: the cassette plate itself carries the switch; only its lower corner
  // is extended so that both slots keep >=2.5 mm around the nut pockets.
  if(side<0)p108f_xz(-1,223,233)hull(){
    for(q=[low_switch_a,low_switch_b],t=[-1,1])translate(p108f_low_sw_xz(q+[0,t*low_sw_adjust]))circle(r=6.5);
    translate([P[0],P[2]])circle(r=17);
  }
  // No notch between the stop plate and that corner.
  if(side<0)p108f_xz(-1,223,233)hull(){
    translate([344,57])circle(r=9);
    translate(p108f_low_sw_xz(low_switch_a-[0,low_sw_adjust]))circle(r=6.5);
  }
  else p108f_switch_pose(side)difference(){
    translate([0,228,0])cube([30,10,18],center=true);
    for(q=[[-11.1,-5.1],[11.1,5.1]])hull()for(t=[-1.5,1.5])
      translate([q[0]+t*.5,228,q[1]-t*.8660254])
        rotate([90,0,0])cylinder(d=3.2,h=12,center=true);
  }
}
// Low-switch fixing: two identical M3x16 button screws from the inside, plain
// M3 nuts sliding in outer pockets along the slots.  Holes on the REAL diagonal:
// (u +11.1, w -5.1) and (u -11.1, w +5.1).
low_switch_a=[-11.1,-5.1];
low_switch_b=[11.1,5.1];
low_sw_nut_y=225.95;
function p108f_low_sw_xz(q)=let(b=low_sw_press,c=p108f_low_sw_c()+q[0]*[-sin(b),cos(b)]+q[1]*[cos(b),sin(b)])[P[0]+c[0],P[2]+c[1]];
module p108f_low_switch_pockets(){
  p108f_low_switch_frame(){
    // Body and rear terminal, terminals + female connectors, lever blade.
    p108f_uw_box([-14.6,14.6],[-16.5,10],[200,low_sw_floor]);
    p108f_uw_box([-36,-14],[-9,9],[200,low_sw_floor]);
    p108f_uw_box([-14,24],[8,17],[200,222.95]);
    for(q=[low_switch_a,low_switch_b])hull()for(t=[-1,1])translate([q[0],0,q[1]+t*low_sw_adjust]){
      translate([0,-low_sw_nut_y,0])rotate([90,30,0])cylinder(d=5.75/cos(30),h=8,$fn=6);
    }
    for(q=[low_switch_a,low_switch_b])hull()for(t=[-1,1])translate([q[0],0,q[1]+t*low_sw_adjust])
      translate([0,-220,0])rotate([90,0,0])cylinder(d=3.3,h=12);
  }
}
module p108f_low_switch_fixing(q){
  color([.70,.72,.75])p108f_low_sw_pose()translate([q[0],0,q[1]]){
    y0=low_sw_floor-.05-low_sw_body[1];
    translate([0,-y0,0])rotate([90,0,0])cylinder(d=3,h=16);
    translate([0,-y0+1.65,0])rotate([90,0,0])cylinder(d=5.7,h=1.65);
    translate([0,-low_sw_nut_y,0])rotate([90,30,0])cylinder(d=6.35,h=2.4,$fn=6);
  }
}
module p108f_low_switch_screw(){p108f_low_switch_fixing(low_switch_a);}
module p108f_low_switch_screw_b(){p108f_low_switch_fixing(low_switch_b);}
module p108f_microswitch_body(side=1){
  yc=side<0?low_sw_yc:238.35;
  module b()color([.18,.18,.20])difference(){
    translate([0,yc,0])cube([28,10.3,16],center=true);
    for(q=[[-11.1,-5.1],[11.1,5.1]])
      translate([q[0],yc,q[1]])rotate([90,0,0])cylinder(d=3.1,h=12,center=true);
  }
  if(side<0)p108f_low_sw_pose()b(); else p108f_switch_pose(side)b();
}
// Terminals with 4.8 mm female connectors and wire: two at the far end, one on
// the back, whose tongue direction is unknown, so the whole back is reserved.
module p108f_low_switch_terminals(){
  color([.80,.45,.20])p108f_low_sw_pose(){
    for(w=[-6.5,1])p108f_uw_box([-34,-14.01],[w,w+5.5],[-low_sw_yc-4,-low_sw_yc+4]);
    p108f_uw_box([-14,14],[-14.5,-8.01],[-low_sw_yc-4,-low_sw_yc+4]);
  }
}
// Bent lever with its contact point at height w (free, click or pressed).
module p108f_low_switch_lever(w=low_sw_w_free){
  module at(q,d)translate([q[0],low_sw_yc,-q[1]])rotate([90,0,0])cylinder(d=d,h=low_sw_blade[0],center=true);
  color([.72,.74,.76])p108f_low_sw_pose()
    translate([low_sw_hinge[0],0,-low_sw_hinge[1]])rotate([0,p108f_lever_rot(w),0])translate([-low_sw_hinge[0],0,low_sw_hinge[1]]){
      hull(){at(low_sw_hinge,low_sw_blade[1]);at(low_sw_elbow,low_sw_blade[1]);}
      hull(){at(low_sw_elbow,low_sw_blade[1]);at(low_sw_hinge+low_sw_tip0,2*low_sw_tip_r);}
    }
}
module p108f_microswitch_lever(side=1,a=angle){
  if(side<0)p108f_low_switch_lever(p108f_lever_w(a));
  // Y+ still carries the generic V-15 model: same error, open item.
  else p108f_switch_pose(side)color([.72,.74,.76])hull(){
    translate([-9,238.35,-13.2])rotate([90,0,0])cylinder(d=1.5,h=2,center=true);
    translate([9,238.35,-13.2])rotate([90,0,0])cylinder(d=4.8,h=2,center=true);
  }
}
module p108f_microswitch(side=1,a=angle){p108f_microswitch_body(side);p108f_microswitch_lever(side,a);}

module p108f_limit_pin(side=1,a=angle){
  // M6x35 starts under the outside head, on top of the 1.6 mm washer, at
  // |Y|245.6 and ends at |Y|210.6.  The
  // standard nut is captive in the tongue's inner-face pocket and never
  // crosses |Y|234; the head/washer remain serviceable from outside.
  p108f_moving(a){
    translate([48*cos(152.5),side*228.1,48*sin(152.5)])rotate([90,0,0])
      color([.68,.70,.73])cylinder(d=6,h=35,center=true);
    translate([48*cos(152.5),side*236.6,48*sin(152.5)])rotate([90,0,0])
      color([.58,.60,.63])cylinder(d=11.55,h=5,center=true,$fn=6);
    translate([48*cos(152.5),side*244.8,48*sin(152.5)])rotate([90,0,0])
      color([.66,.68,.71])cylinder(d=12,h=1.6,center=true);
    translate([48*cos(152.5),side*247.3,48*sin(152.5)])rotate([90,0,0])
      color([.68,.70,.73])cylinder(d=10.5,h=3.4,center=true);
  }
}

// X-Z profile extruded over |Y| = y0..y1 on the chosen side.
module p108f_xz(side,y0,y1){translate([0,side>0?y1:-y0,0])rotate([90,0,0])linear_extrude(y1-y0)children();}
// Stage 3d: silhouette of the front wheel-drive motor in X-Z (FIT0403 envelope
// D40 at X300/Z85, bracket up to Z101, flange measured at X277) plus 3.5 mm.
// It is cut through the whole |Y| depth, so the cassette also slides in from
// inboard with the motor already fitted.
drive_gap=3.5;
module p108f_drive_relief_2d(){
  offset(r=-8)offset(r=8)offset(r=drive_gap){
    translate([300,85])circle(d=40,$fn=96);
    translate([277,0])square([43,101]);
  }
}
// M4x40 console bolts: nyloc and washer stand inboard of the console face.
console_bolts=[[242,131],[242,164],[304,128],[280,166]];
module p108f_console_bolt(p){
  color([.70,.72,.75])translate([p[0],0,p[1]]){
    translate([0,-196.4,0])rotate([90,0,0])cylinder(d=4,h=40);
    translate([0,-236.4,0])rotate([90,0,0])cylinder(d=7.6,h=2.2);
    translate([0,-235.6,0])rotate([90,0,0])cylinder(d=9,h=.8);
    translate([0,-202.55,0])rotate([90,0,0])cylinder(d=9,h=.8);
    translate([0,-197.55,0])rotate([90,0,0])cylinder(d=8.08,h=5,$fn=6);
  }
}
module p108f_console_bolts(){for(p=console_bolts)p108f_console_bolt(p);}

// Load path: bolt plate, then a beam over the drive motor, then down in front
// of it to the pivot plate.  The beam lies inboard of the console and the knee.
cas_in=186;                   // inboard face of the beam
module p108f_cassette_solid(side){
  module c(x,z,r)translate([x,z])circle(r=r);
  // Bolt plate and trunk; seat on the arch at |Y|203.2.
  p108f_xz(side,cas_in,207)hull(){c(258,80,15);c(258,114,15);}
  // Beam over the motor.
  p108f_xz(side,cas_in,207)hull(){c(258,114,15);c(300,128,14);c(318,128,14);}
  // Slab between motor and console: ties the beam to the pivot plate.
  p108f_xz(side,200,233)translate([262,104])square([66,15.5]);
  // Corner block in front of the console, then the leg in front of the motor.
  p108f_xz(side,cas_in,233)intersection(){
    hull(){c(318,128,14);c(318,112,13);}
    translate([314.7,60])square([60,100]);
  }
  p108f_xz(side,208,233)hull(){c(327.4,67,3.9);c(330,97,9);c(318,128,14);}
  // Pivot plate, same outline as before.
  hull(){p108e_yboss([320,side*228,105],28,10);p108e_yboss([P[0],side*227.5,P[2]],34,9);}
}

// ---- 608ZZ seat, open from inboard (2027-01-02).  The bearing is pushed in
// after printing, against the printed outboard lip, and is held by a screwed
// C-shaped plate.  Bearing at |Y|224..231 as before; 0.1 mm float on each side.
bearing_seat_d=22.2;          // real 608ZZ confirmed 22.0 x 7.0 by the user; printed fit: see coupon
bearing_lead_in=.6;
bearing_lip_y=231.1;          // outboard lip, Ø14.5 opening
ret_face=223;                 // inboard face of the pivot plate
ret_t=3;                      // ring thickness, heads stay clear of the A1 wheel
ret_r=15.3;ret_a=[100,260];   // M3 stations; +X is closed by the A1 wheel
ret_press_d=[19.4,21.6];      // contact on the outer ring only
ret_clear_x=7.6;
function p108f_ret_xz(i)=ret_r*[cos(ret_a[i]),sin(ret_a[i])];
module p108f_bearing_seat_cut(side){
  translate([P[0],0,P[2]])rotate([side>0?-90:90,0,0])
    rotate_extrude($fn=180)polygon([[0,ret_face-15],[bearing_seat_d/2+bearing_lead_in,ret_face-15],
      [bearing_seat_d/2+bearing_lead_in,ret_face],[bearing_seat_d/2,ret_face+bearing_lead_in],
      [bearing_seat_d/2,bearing_lip_y],[0,bearing_lip_y]]);
}
// Ruthex RX-M3x5.7 from inboard (hole Ø4.0, 6.7 deep), then Ø3.4 right through
// so that M3x8, x10 or x12 all fit without bottoming.
module p108f_retainer_holes(side){
  for(i=[0,1])translate([P[0],0,P[2]])translate([p108f_ret_xz(i)[0],0,p108f_ret_xz(i)[1]]){
    p108e_yboss([0,side*(ret_face+6.7/2-.5),0],4.0,7.7);
    p108e_yboss([0,side*(ret_face+6),0],3.4,14);
  }
}
module p108f_retainer_lugs(side){
  p108f_xz(side,ret_face,233)translate([P[0],P[2]])for(i=[0,1])hull(){circle(r=12);translate(p108f_ret_xz(i))circle(r=5);}
  p108f_xz(side,ret_face,233)translate([P[0],P[2]])circle(r=17);
}
module p108f_bearing_retainer(side=-1){
  color([.30,.55,.75])difference(){
    union(){
      p108f_xz(side,ret_face-ret_t,ret_face)translate([P[0],P[2]])
        for(i=[0,1])hull(){circle(r=13,$fn=96);translate(p108f_ret_xz(i))circle(r=4);}
      // Presses above and below only, next to the screws: the thin +X side
      // carries no bearing load.
      p108f_xz(side,ret_face-.1,ret_face+.9)translate([P[0],P[2]])intersection(){
        circle(d=ret_press_d[1],$fn=180);square([2*ret_clear_x,40],center=true);
      }
    }
    // Shield, inner ring and the turning M8 head stay free.
    p108f_xz(side,ret_face-.2,ret_face+2)translate([P[0],P[2]])circle(d=ret_press_d[0],$fn=180);
    p108f_xz(side,ret_face-9,ret_face+2)translate([P[0],P[2]])circle(d=16,$fn=96);
    for(i=[0,1])p108f_xz(side,ret_face-9,ret_face+2)translate([P[0],P[2]]+p108f_ret_xz(i))circle(d=3.4);
    // Open towards the switch: its rear terminal reaches x-8.64 at the +1.5
    // end of the adjustment.
    p108f_xz(side,ret_face-9,ret_face+2)translate([P[0]-ret_clear_x-20,P[2]-30])square([20,60]);
    // 1.6 mm from the A1 wheel over the whole tilt travel.
    for(a=[-4:1.25:21])p108f_moving(a)translate([55,side*129,0])cylinder(r=101.6,h=60,center=true,$fn=240);
  }
}
module p108f_bearing_retainer_screws(side=-1){ // 2x M3x8 button head + 2x RX-M3x5.7
  color([.70,.72,.75])for(i=[0,1])translate([P[0]+p108f_ret_xz(i)[0],0,P[2]+p108f_ret_xz(i)[1]]){
    p108e_yboss([0,side*(ret_face-ret_t+4),0],3,8);
    p108e_yboss([0,side*(ret_face-ret_t-1.65/2),0],5.7,1.65);
    p108e_yboss([0,side*(ret_face+.02+5.7/2),0],3.98,5.7);
  }
}
// Seat coupon: same lip, lead-in and print direction, only 6 mm high.
bearing_coupon_d=[22.1,22.2,22.3];
module p108f_bearing_seat_coupon(){
  difference(){
    union(){
      hull()for(i=[0,2])translate([i*29,0,0])cylinder(r=15,h=6);
      translate([-12,-21,0])cube([82,10,6]);
    }
    for(i=[0:2])translate([i*29,0,0]){
      translate([0,0,-1])cylinder(d=14.5,h=9,$fn=96);
      translate([0,0,1.2])cylinder(d=bearing_coupon_d[i],h=9,$fn=180);
      translate([0,0,6-bearing_lead_in])cylinder(d1=bearing_coupon_d[i],d2=bearing_coupon_d[i]+2*bearing_lead_in+.2,h=bearing_lead_in+.1,$fn=180);
      translate([0,-18,5.2])linear_extrude(2)text(str(bearing_coupon_d[i]),size=5.5,halign="center",valign="center",font="DejaVu Sans:style=Bold");
    }
  }
}

// Fixed pivot cassette: the D34 boss and 608ZZ sit inboard of each cheek.
// The two sides are mirrored; only Y- retains the actuator-console relief.
module p108f_fixed_cassette(side=1,stage2_features=true){
  yc=side*227.5;
  difference(){
    union(){
      difference(){
        p108f_cassette_solid(side);
        // Route around every existing printed P2-93 solid; no new arch hole.
        p293g_arch_assembly();
        // On Y- the actuator saddle shares the knee.  A real 0.4 mm service
        // envelope removes the former 3.50 cm3 overlap without moving it.
        if(side<0)minkowski(){
          union(){p108f_console_inboard();p108f_console_outboard();}
          sphere(r=.4,$fn=8);
        }
      }
      // Both hard stops are duplicated left/right; the switch mount is low
      // on Y- and high on Y+, one purchased switch per limit.
      if(stage2_features){
        p108f_fixed_pivot_pose(0)translate([0,side*228,0])p108f_limit_plate_feature(side);
        p108f_switch_pad_feature(side);
        p108f_retainer_lugs(side);
      }
    }
    p108f_xz(side,150,260)p108f_drive_relief_2d();
    // Wrench room for the two M4 nylocs (nut seat |Y|197, as before), open
    // towards -X, and pockets over the console nuts, open outboard.
    for(z=[80,114])p108f_xz(side,150,197)hull()for(x=[230,255])translate([x,z])circle(r=10);
    p108f_xz(side,150,197)translate([225,114])square([27,30]); // no feather edge above it
    if(side<0)for(p=console_bolts)p108f_xz(side,195.4,260)translate(p)circle(r=7);
    // Through the whole cassette (the old |Y|200.8..212.8 bore left the
    // inboard 3.8 mm closed).
    for(z=[80,114])p108e_yboss([258,side*215,z],4.6,40);
    // Fit onto the printed arch: no plug in the two recesses of the knee, no
    // 0.2 mm film behind its flange, 0.25 mm lateral clearance.
    // The Y seating faces at |Y|203.2 and 211.6 are untouched.
    for(z=[80,114])p108e_yboss([258,side*219.2,z],9.2,32);
    for(t=[[.25,0,0],[-.25,0,0],[0,0,.25],[0,0,-.25],
           [0,.2,0],[0,.6,0],[0,1.5,0],[0,3,0],[0,5,0],[0,7,0],[0,9,0]])
      translate([t[0],side*t[1],t[2]])p293g_arch_assembly();
    // Same for the consoles, installed first: the cassette slides in from
    // inboard, so nothing may hang outboard of them.
    if(side<0)for(d=[.2,.6,1.5,3,6,10,20,35])translate([0,-d,0]){p108f_console_inboard();p108f_console_outboard();}
    // 608ZZ seat, open to the robot centre, and M8 running/assembly axis.
    p108f_bearing_seat_cut(side);
    p108f_retainer_holes(side);
    p108e_yboss([P[0],yc,P[2]],8.4,14);
    // The Ø13 spacer stops on the 608 inner ring, never on the printed lip.
    p108e_yboss([P[0],side*232.75,P[2]],14.5,3.5);
    // Repeat the curved slot in the final cassette difference so the legacy
    // cassette union cannot refill it.  H80 clears the complete Y thickness.
    p108f_fixed_pivot_pose(0)translate([0,side*228,0])
      p108f_arc_sweep(48,6.4,148.74,173.26,2.5,80);
    // Low-switch pockets and slots, also cut last so that neither the arm nor
    // the plate can refill them.
    if(stage2_features&&side<0)p108f_low_switch_pockets();
    // Y+ switch: driver access from inboard through the corner block.
    if(stage2_features&&side>0)p108f_switch_pose(1)for(q=[[-11.1,-5.1],[11.1,5.1]])
      hull()for(t=[-1.5,1.5])translate([q[0]+t*.5,222.5,q[1]-t*.8660254])rotate([90,0,0])cylinder(d=6.4,h=70);
  }
}

// Cassette shape up to stage 3c, kept ONLY as the cutter for the deck reliefs:
// upper_deck_L is already printed, so its notch must not follow later cassette
// changes.  The real cassette is p108f_fixed_cassette() and is gated against it.
module p108f_cassette_stage3c_envelope(side=1){
  yc=side*227.5;
  difference(){
    union(){
      difference(){
        union(){
          hull(){p108e_yboss([258,side*202,80],30,10);p108e_yboss([320,side*228,105],28,10);}
          hull(){p108e_yboss([258,side*202,114],30,10);p108e_yboss([320,side*228,105],28,10);}
          hull(){p108e_yboss([320,side*228,105],28,10);p108e_yboss([P[0],yc,P[2]],34,9);}
        }
        // Route around every existing printed P2-93 solid (the lower foot
        // overlaps the knee envelope here too).  Pads below restore contact
        // only at the two existing knee bolt stations: no new arch hole.
        p293g_arch_assembly();
        // On Y- the actuator saddle shares the knee.  A real 0.4 mm service
        // envelope removes the former 3.50 cm3 overlap without moving it.
        if(side<0)minkowski(){
          union(){p108f_console_inboard();p108f_console_outboard();}
          sphere(r=.4,$fn=8);
        }
      }
    }
    // Through the whole cassette (the old |Y|200.8..212.8 bore left the
    // inboard 3.8 mm closed).
    for(z=[80,114])p108e_yboss([258,side*215,z],4.6,40);
    // Fit onto the printed arch (Y- bench side): no plug in the two recesses of
    // the knee, no 0.2 mm film behind its flange, 0.25 mm lateral clearance.
    // The Y seating faces at |Y|203.2 and 211.6 are untouched.
    if(side<0){
      for(z=[80,114])p108e_yboss([258,-219.2,z],9.2,32);
      for(t=[[.25,0,0],[-.25,0,0],[0,0,.25],[0,0,-.25],
             [0,-.2,0],[0,-.6,0],[0,-1.5,0],[0,-3,0],[0,-5,0],[0,-7,0],[0,-9,0]])
        translate(t)p293g_arch_assembly();
      // Same for the consoles, installed first: the cassette slides in from
      // inboard, so nothing may hang outboard of them.
      for(d=[.2,.6,1.5,3,6,10,20,35])translate([0,-d,0]){p108f_console_inboard();p108f_console_outboard();}
    }
    // 608ZZ press seat Ø22.2 x7.2 and M8 running/assembly axis.
    p108e_yboss([P[0],yc,P[2]],22.2,7.2);
    p108e_yboss([P[0],yc,P[2]],8.4,14);
    // The low head (ISO 7380 M8, up to Ø14.0) and Ø13 spacer stop on the 608
    // inner ring; neither may bear on the printed cassette.
    p108e_yboss([P[0],side*222.25,P[2]],15.0,3.5);
    p108e_yboss([P[0],side*232.75,P[2]],14.5,3.5);
    // Repeat the curved slot in the final cassette difference so the legacy
    // cassette union cannot refill it.  H80 clears the complete Y thickness.
    p108f_fixed_pivot_pose(0)translate([0,side*228,0])
      p108f_arc_sweep(48,6.4,148.74,173.26,2.5,80);
  }
}

// Stage 3d fit gauge: the cassette silhouette as a flat 4 mm sheet on the same
// seat as the real part, the inboard face of the arch foot at |Y|203.2.  That
// plane (|Y|199.2..203.2) cuts through the real motor body (|Y|169..240).
// Printed 2027-01; a new export would also show the later bearing-retainer lugs.
module p108f_cassette_L_fit_gauge(){
  difference(){
    union(){
      p108f_xz(-1,199.2,203.2)projection(cut=false)rotate([-90,0,0])p108f_fixed_cassette(-1);
      p108f_xz(-1,199.2,203.2)translate([P[0],P[2]])circle(r=12);
    }
    p108e_yboss([P[0],-200,P[2]],8.4,40); // M8 bolt marks the pivot axis
    for(t=[[0,0,0],[.25,0,0],[-.25,0,0],[0,0,.25],[0,0,-.25]])translate(t)p293g_arch_assembly();
    for(p=console_bolts)p108f_xz(-1,150,260)translate(p)circle(r=7);
  }
}

module p108f_as5600_mount(){
  difference(){
    union(){
      // 28 x 28 x 1.6 perimeter plate. Its inner face meets, but does not
      // enter, the measured outer face of the existing 2.6 mm PCB model.
      difference(){translate([-14,-14,0])cube([28,28,1.6]);translate([-12,-12,-1])cube([24,24,4]);}
      // Four connected pads clamp only the PCB mounting-hole annuli. The
      // nut-arm bosses end at the opposite PCB face and never cross it.
      for(x=[-8,8],y=[-8,8])hull(){
        translate([x,y,0])cylinder(d=6,h=1.6);
        translate([x<0?-12:12,y,0])cylinder(d=4,h=1.6);
      }
    }
    translate([0,0,-1])cylinder(d=17,h=21);
    for(x=[-8,8],y=[-8,8])translate([x,y,-1])cylinder(d=3.2,h=5);
  }
}
module p108f_magnet_cap(){
  difference(){
    union(){
      // The keyed hub reaches the Y- arm sleeve; the body contains an M4
      // nut inserted during printing, so the cap cannot slip around the stud.
      translate([0,0,-5.4])cylinder(d=8,h=5.4);
      cylinder(d=13,h=3);
      translate([0,0,3])cylinder(d=14,h=4);
    }
    translate([0,0,-6])cylinder(d=4.3,h=11.2);
    translate([0,0,2.2])cylinder(d=8.3,h=3.4,center=true,$fn=6);
    translate([0,0,5])cylinder(d=4.2,h=2.2);
  }
}

// Temporary PETG sleeves for the Ø8.2 bores of the printed arch foot (hand
// test only; steel/brass OD8/ID4.3 before any motor load or launch).
module p108f_foot_sleeve(h){difference(){cylinder(d=7.9,h=h);translate([0,0,-1])cylinder(d=4.4,h=h+2);}}
module p108f_foot_sleeves_print(){for(i=[0,1]){translate([i*14,0,0])p108f_foot_sleeve(5);translate([i*14,14,0])p108f_foot_sleeve(8);}}
module p108f_cassette_bolt(z=80){
  // M4x50 button head outside on a Ø10x1 washer, sleeves 5 and 8 in the foot
  // bores, washer 0.8 and nyloc on the inboard cassette face |Y|197.
  color([.70,.72,.75])translate([258,0,z]){
    translate([0,-187.8,0])rotate([90,0,0])cylinder(d=4,h=50);
    translate([0,-237.8,0])rotate([90,0,0])cylinder(d=7.6,h=2.2);
    translate([0,-236.8,0])rotate([90,0,0])difference(){cylinder(d=10,h=1);translate([0,0,-1])cylinder(d=3.9,h=3);}
    translate([0,-196.2,0])rotate([90,0,0])cylinder(d=9,h=.8);
    translate([0,-191.2,0])rotate([90,0,0])cylinder(d=8.08,h=5,$fn=6);
    translate([0,-231.75,0])rotate([90,0,0])p108f_foot_sleeve(5);
    translate([0,-203.3,0])rotate([90,0,0])p108f_foot_sleeve(8);
  }
}

// Purchased/reference hardware envelopes.
module p108f_608(){difference(){cylinder(d=22,h=7,center=true);cylinder(d=8.05,h=9,center=true);}}
module p108f_m8_bolt_washer(side=1){
  // ISO 7380-1 M8x25 low head: head inboard, threaded end outboard.
  color([.72,.74,.76])p108e_yboss([P[0],side*236.5,P[2]],8,25);
  color([.55,.57,.60])p108e_yboss([P[0],side*221.8,P[2]],13.5,4.4);
  // ISO 7089 washer 16 x 1.6 and DIN 985 nyloc AF13 x 8.  Both enter the
  // 5 mm cheek counterbore, leaving 5 mm printed material below the washer.
  color([.62,.64,.67])p108e_yboss([P[0],side*239.8,P[2]],16,1.6);
}
module p108f_m8_shaft(side=1){p108f_m8_bolt_washer(side);p108f_m8_spacer(side);p108f_m8_nyloc(side);}
module p108f_m8_spacer(side=1){
  color([.48,.50,.53])difference(){
    p108e_yboss([P[0],side*232.5,P[2]],13,3);
    p108e_yboss([P[0],side*232.5,P[2]],8.3,4);
  }
}
module p108f_m8_nyloc(side=1){
  color([.58,.60,.63])difference(){
    translate([P[0],side*244.6,P[2]])rotate([90,0,0])cylinder(d=15.02,h=8,center=true,$fn=6);
    p108e_yboss([P[0],side*244.6,P[2]],8,9);
  }
}
// Two M4 studs are threaded into captive standard nuts in the trunnion.
// In screw-local coordinates +Y maps toward world Y- (the encoder side).
module p108f_trunnion_pin(side=1){
  a=side>0?15.2:-32.2;
  b=side>0?36.2:-15.2;
  color([.66,.68,.71])translate([0,(a+b)/2,0])rotate([90,0,0])cylinder(d=4,h=abs(b-a),center=true);
}
module p108f_trunnion_nut(side=1){
  color([.78,.52,.16])difference(){
    translate([0,side*19.8,0])rotate([90,0,0])cylinder(d=8.08,h=3.2,center=true,$fn=6);
    translate([0,side*19.8,0])rotate([90,0,0])cylinder(d=3.35,h=4.2,center=true);
  }
}
module p108f_cap_nut(){
  color([.60,.62,.65])difference(){
    translate([0,0,2.2])cylinder(d=8.08,h=3.2,center=true,$fn=6);
    translate([0,0,2.2])cylinder(d=3.35,h=4.2,center=true);
  }
}
module p108f_pin_nyloc(){
  color([.60,.62,.65])difference(){
    translate([0,-29.2,0])rotate([90,0,0])cylinder(d=8.08,h=5,center=true,$fn=6);
    translate([0,-29.2,0])rotate([90,0,0])cylinder(d=3.35,h=6,center=true);
  }
}
module p108f_kfl08(){
  // Flange ears lie on local Y, over the two cradle holes at v=+-18.
  color([.42,.45,.48])rotate([0,0,90])difference(){
    union(){
      hull()for(x=[-18,18])translate([x,0,-17.5])cylinder(d=10,h=4);
      translate([0,0,-17.5])cylinder(d=27,h=12);
    }
    translate([0,0,-18])cylinder(d=8.3,h=14);
    for(x=[-18,18])translate([x,0,-18])cylinder(d=6,h=6);
  }
}
module p108f_kfl_screw(s=1){
  // M5x16 ISO 10642 (length includes the head) with DIN 934 nut, AF8 x 4.
  color([.70,.72,.75])translate([0,s*18,0]){
    translate([0,0,-23.4])cylinder(d=5,h=16);
    translate([0,0,-23.4])cylinder(d1=10,d2=5,h=2.5);
    translate([0,0,-13.5])cylinder(d=9.24,h=4,$fn=6);
  }
}
// Purchased motor in cradle coordinates: face at z=-20, body along +z.
module p108f_fit0186(){
  p108f_motor_frame(p108f_c()){
    color([.45,.47,.50])difference(){
      translate([motor_offset,0,0])cylinder(d=motor_d,h=motor_len);
      // M3 thread depth is not measured; 5 mm only makes room for the model.
      for(a=[30:60:330])translate([motor_offset+motor_pcd/2*cos(a),motor_pcd/2*sin(a),-1])cylinder(d=3.2,h=6);
    }
    color([.70,.72,.74])translate([0,0,-motor_ring_h])cylinder(d=motor_ring_d,h=motor_ring_h+.01);
    color([.70,.72,.74])translate([0,0,-motor_shaft_len])intersection(){
      cylinder(d=6,h=motor_shaft_len);translate([-3,-3,0])cube([5.5,6,motor_shaft_len]);
    }
  }
}
module p108f_motor_screws(){
  // Stock M3x8 flanged button head (ISO 7380-2, no washer) on the flat
  // underside: 8 - 4.6 mm floor = 3.4 mm of thread in the motor.
  color([.70,.72,.75])p108f_motor_frame(p108f_c(),-24.6)for(a=motor_holes)
    translate([motor_offset+motor_pcd/2*cos(a),motor_pcd/2*sin(a),0]){
      cylinder(d=3,h=8);
      translate([0,0,-1.65])cylinder(d=7,h=1.65);
    }
}
module p108f_tr8(){translate([0,0,-35])cylinder(d=8,h=200);}
module p108f_g14(){p108e_tr8_nut_model();}
module p108f_pulleys_belt(){
  // Slide both pulleys and the belt 7.5 mm along their unchanged axes to
  // clear the P2-105a basket; shaft centres and C=60 stay unchanged.
  translate([0,0,-33.5])p108e_gt2_pulley(8);
  translate(p108f_dd(p108f_c())+[0,0,-33.5])p108e_gt2_pulley(6);
  // Hardware envelope: exact pitch-centre distance, conservative belt skin.
  color([.1,.1,.1])translate([0,0,-28.5])linear_extrude(6,center=true)difference(){
    hull()for(p=[[0,0],p108f_dd(p108f_c())])translate(p)circle(r=7.4);
    hull()for(p=[[0,0],p108f_dd(p108f_c())])translate(p)circle(r=5.4);
  }
}
module p108f_pulleys_belt_clearance(clearance=2){
  minkowski(){p108f_pulleys_belt();sphere(r=clearance,$fn=12);}
}

module p108f_pivot_assembly(a=angle){
  color([.13,.36,.66])for(s=[-1,1])p108f_fixed_cassette(s);
  for(s=[-1,1]){p108f_microswitch(s,a);p108f_limit_pin(s,a);}
  p108f_low_switch_screw();p108f_low_switch_screw_b();p108f_low_switch_terminals();
  color([.45,.47,.50])for(s=[-1,1])translate([P[0],s*227.5,P[2]])rotate([90,0,0])p108f_608();
  for(s=[-1,1])p108f_m8_shaft(s);
  for(s=[-1,1]){p108f_bearing_retainer(s);p108f_bearing_retainer_screws(s);}
}

module p108f_actuator(a=angle){
  color([.18,.40,.66]){p108f_console_inboard();p108f_console_outboard();}
  p108f_screw_pose(a){
    color([.68,.22,.74])p108f_cradle();
    p108f_kfl08();
    for(s=[-1,1])p108f_kfl_screw(s);
    p108f_fit0186();
    p108f_motor_screws();
    color([.72,.74,.76])p108f_tr8();
    p108f_pulleys_belt();
  }
  p108f_moving(a){
    color([.68,.22,.74])p108f_nut_arm();
    color([.12,.58,.28])translate([0,-224.5,110])rotate([-90,0,0])p108f_as5600_mount();
    translate([0,-222.1,110])rotate([-90,0,0])p108e_as5600_board();
  }
  p108f_screw_pose(a,p108f_gp(a)){
    color([.68,.22,.74])p108f_nut_trunnion();
    p108f_g14();
    for(s=[-1,1]){
      p108f_trunnion_pin(s);
      p108f_trunnion_nut(s);
    }
    p108f_pin_nyloc();
    translate([0,31.8,0])rotate([-90,0,0]){
      color([.76,.18,.62])p108f_magnet_cap();
      p108f_cap_nut();
    }
  }
}

module p108f_motion_assembly(a=angle){p108f_pivot_assembly(a);p108f_actuator(a);}

if(part=="console_inboard")translate([-225,260,-120])p108f_console_inboard();
else if(part=="console_outboard")translate([-225,245,-120])p108f_console_outboard();
else if(part=="cradle")translate([30,80,30])p108f_cradle();
else if(part=="nut_trunnion")translate([20,25,12])p108f_nut_trunnion();
else if(part=="nut_arm")translate([25,205,-58])p108f_nut_arm();
else if(part=="fixed_cassette_L")rotate([90,0,0])p108f_fixed_cassette(-1);
else if(part=="fixed_cassette_R")rotate([-90,0,0])p108f_fixed_cassette(1);
else if(part=="cassette_L_fit_gauge")p108f_cassette_L_fit_gauge();
else if(part=="as5600_mount")p108f_as5600_mount();
else if(part=="magnet_cap")p108f_magnet_cap();
else if(part=="foot_sleeves")p108f_foot_sleeves_print();
else if(part=="assembly")p108f_motion_assembly(angle);
else assert(false,str("unknown P2-108f motion part: ",part));
