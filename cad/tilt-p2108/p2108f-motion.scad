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
  }
}
module p108f_console_inboard(){union(){translate([0,-221.6,0])p108f_saddle_half(1);p108f_fixed_fork();}}
module p108f_console_outboard(){
  difference(){
    translate([0,-221.6,0])p108f_saddle_half(-1);
    for(p=[[242,131],[242,164],[304,128],[280,166]])p108f_yhole([p[0],-237.6,p[1]],9.6,4);
  }
}

// Cradle local axes: X=normal, Y=-world-Y, Z=Tr8 axis. The KFL08 uses the
// measured 36 mm mounting pitch/6 mm holes; FIT0186 slots give C=58..63 mm.
module p108f_cradle(){
  difference(){
    union(){
      hull(){
        translate([0,0,-21.6])cube([32,56,8],center=true);
        // Raise only the basket-facing skin 3.5 mm; FIT0186 centre, slots and
        // screw axes below remain unchanged.  This preserves the full 8 mm
        // carrier thickness while clearing the P2-105a envelope at -3 deg.
        for(c=[58,63])translate(p108f_dd(c)+[0,0,-20.6])cylinder(d=50,h=8,center=true);
      }
      for(v=[-18,18]){
        translate([26,v,7])cube([16,8,62],center=true);
        translate([18,v,0])cube([24,8,16],center=true);
        translate([0,v,0])rotate([90,0,0])cylinder(d=20,h=8,center=true);
      }
    }
    translate([0,0,-20])cylinder(d=27,h=45,center=true);
    for(v=[-18,18])translate([0,v,-22])cylinder(d=6.2,h=16,center=true);
    hull()for(c=[58,63])translate(p108f_dd(c)+[0,0,-25])cylinder(d=37.6,h=24,center=true);
    for(a=[0:60:300])hull()for(c=[58,63])
      translate(p108f_dd(c)+[15.5*cos(a),15.5*sin(a),-24])cylinder(d=3.4,h=16,center=true);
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
        translate([-14,y-2,66])cube([28,4,4]);
        translate([0,y,101])rotate([90,0,0])cylinder(d=20,h=4,center=true);
      }
      for(y=[-204,-156]){
        translate([0,y,101])cube([24,4,18],center=true);
        translate([0,y,110])rotate([90,0,0])cylinder(d=20,h=4,center=true);
      }
      // Four long M3 bosses stop at the PCB inner face. The board and the
      // separate outer clamp are therefore bolted directly to the nut arm.
      for(x=[-8,8],z=[102,118])
        translate([x,-212.8,z])rotate([90,0,0])cylinder(d=6,h=13.8,center=true);
    }
    for(x=[-13,13],y=[-193,-167])translate([x,y,59])cylinder(d=4.6,h=10);
    for(y=[-204,-156])p108f_yhole([0,y,110],4.6,6);
    for(x=[-8,8],z=[102,118])p108f_yhole([x,-212.8,z],3.2,16);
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
module p108f_switch_pose(side=1){
  c=side<0?[-20.57,26.59]:[-59.39,42.92];
  a=side<0?-59:110.5;
  translate([P[0]+c[0],0,P[2]+c[1]])rotate([0,-a,0])children();
}
module p108f_switch_pad_feature(side=1){
  yc=side<0?-229:228;
  h=side<0?8:10;
  toward=side<0?[-0.5,-0.8660254]:[0.5,-0.8660254];
  p108f_switch_pose(side)difference(){
    translate([0,yc,0])cube([30,h,18],center=true);
    for(q=[[-11.1,-5.1],[11.1,5.1]])hull()for(t=[-1.5,1.5])
      translate([q[0]+t*toward[0],yc,q[1]+t*toward[1]])
        rotate([90,0,0])cylinder(d=3.2,h=h+2,center=true);
  }
}
module p108f_microswitch_body(side=1){
  yc=side<0?-219.65:238.35;
  p108f_switch_pose(side)color([.18,.18,.20])difference(){
    translate([0,yc,0])cube([28,10.3,16],center=true);
    for(q=[[-11.1,-5.1],[11.1,5.1]])
      translate([q[0],yc,q[1]])rotate([90,0,0])cylinder(d=3.1,h=12,center=true);
  }
}
module p108f_microswitch_lever(side=1){
  // The lever runs in the middle of the 10.3 mm body thickness.
  yc=side<0?-219.65:238.35;
  roller_x=side<0?-9:9;
  p108f_switch_pose(side)color([.72,.74,.76])hull(){
    translate([-roller_x,yc,-13.2])rotate([90,0,0])cylinder(d=1.5,h=2,center=true);
    translate([roller_x,yc,-13.2])rotate([90,0,0])cylinder(d=4.8,h=2,center=true);
  }
}
module p108f_microswitch(side=1){p108f_microswitch_body(side);p108f_microswitch_lever(side);}

module p108f_limit_pin(side=1,a=angle){
  // M6x40 shank spans cheek, slot and the compact switch lever; the outside
  // nut/washer is represented without introducing a special collision case.
  p108f_moving(a){
    translate([48*cos(152.5),side*226.5,48*sin(152.5)])rotate([90,0,0])
      color([.68,.70,.73])cylinder(d=6,h=35,center=true);
    translate([48*cos(152.5),side*247,48*sin(152.5)])rotate([90,0,0])
      color([.58,.60,.63])cylinder(d=11.55,h=5,center=true,$fn=6);
  }
}

// Fixed pivot cassette: the Ø34 boss and 608ZZ sit inboard of each cheek.
// The two sides are mirrored; only Y- retains the actuator-console relief.
module p108f_fixed_cassette(side=1,stage2_features=true){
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
      // Both hard stops are duplicated left/right; the switch mount is low
      // on Y- and high on Y+, one purchased switch per limit.
      if(stage2_features){
        p108f_fixed_pivot_pose(0)translate([0,side*228,0])p108f_limit_plate_feature(side);
        p108f_switch_pad_feature(side);
      }
    }
    for(z=[80,114])p108e_yboss([258,side*206.8,z],4.6,12);
    // 608ZZ press seat Ø22.2 x7.2 and M8 running/assembly axis.
    p108e_yboss([P[0],yc,P[2]],22.2,7.2);
    p108e_yboss([P[0],yc,P[2]],8.4,14);
    // The low head and Ø13 spacer stop on the 608 inner ring; these two
    // service bores prevent either from bearing on the printed cassette.
    p108e_yboss([P[0],side*222.25,P[2]],13.7,3.5);
    p108e_yboss([P[0],side*232.75,P[2]],13.4,3.5);
    // Repeat the curved slot in the final cassette difference so the legacy
    // cassette union cannot refill it.  H80 clears the complete Y thickness.
    p108f_fixed_pivot_pose(0)translate([0,side*228,0])
      p108f_arc_sweep(48,6.4,148.74,173.26,2.5,80);
    // Low-switch pocket to |Y|225.2, also cut last so that neither the arm
    // nor the plate can refill it.
    if(stage2_features&&side<0)p108f_switch_pose(side)
      translate([0,-215.2,0])cube([29,20,17],center=true);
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
  color([.42,.45,.48])difference(){
    union(){
      hull()for(x=[-18,18])translate([x,0,-17.5])cylinder(d=10,h=4);
      translate([0,0,-17.5])cylinder(d=27,h=12);
    }
    translate([0,0,-18])cylinder(d=8.3,h=14);
    for(x=[-18,18])translate([x,0,-18])cylinder(d=6,h=6);
  }
}
// Reuse the robot's FIT0186 geometry, flipped so its output points toward the
// negative local screw axis as in the proven P2-93g packaging study.
module p108f_fit0186(){translate(p108f_dd(centres)+[0,0,-20])rotate([180,0,0])p108d_fit0186_model();}
module p108f_tr8(){translate([0,0,-35])cylinder(d=8,h=200);}
module p108f_g14(){p108e_tr8_nut_model();}
module p108f_pulleys_belt(){
  // Slide both pulleys and the belt 7.5 mm along their unchanged axes to
  // clear the P2-105a basket; shaft centres and C=60 stay unchanged.
  translate([0,0,-33.5])p108e_gt2_pulley(8);
  translate(p108f_dd(centres)+[0,0,-33.5])p108e_gt2_pulley(6);
  // Hardware envelope: exact pitch-centre distance, conservative belt skin.
  color([.1,.1,.1])translate([0,0,-28.5])linear_extrude(6,center=true)difference(){
    hull()for(p=[[0,0],p108f_dd(centres)])translate(p)circle(r=7.4);
    hull()for(p=[[0,0],p108f_dd(centres)])translate(p)circle(r=5.4);
  }
}
module p108f_pulleys_belt_clearance(clearance=2){
  minkowski(){p108f_pulleys_belt();sphere(r=clearance,$fn=12);}
}

module p108f_pivot_assembly(a=angle){
  color([.13,.36,.66])for(s=[-1,1])p108f_fixed_cassette(s);
  for(s=[-1,1]){p108f_microswitch(s);p108f_limit_pin(s,a);}
  color([.45,.47,.50])for(s=[-1,1])translate([P[0],s*227.5,P[2]])rotate([90,0,0])p108f_608();
  for(s=[-1,1])p108f_m8_shaft(s);
}

module p108f_actuator(a=angle){
  color([.18,.40,.66]){p108f_console_inboard();p108f_console_outboard();}
  p108f_screw_pose(a){
    color([.68,.22,.74])p108f_cradle();
    p108f_kfl08();
    p108f_fit0186();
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
else if(part=="as5600_mount")p108f_as5600_mount();
else if(part=="magnet_cap")p108f_magnet_cap();
else if(part=="assembly")p108f_motion_assembly(angle);
else assert(false,str("unknown P2-108f motion part: ",part));
