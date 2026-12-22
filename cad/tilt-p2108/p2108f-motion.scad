// P2-108f Stage 1.1 — real tilt motion, HOLD for user review.
// Geometry copied/adapted from the PARKED P2-93g study; this file never uses
// that source or its exporter. Existing printed P2-93/P2-78 parts are unchanged.
use <../arch-tilt-p293/p293d-arch-candidate.scad>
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
  translate([0,-s*.25,0])intersection(){
    difference(){
      translate([275.5,0,146])cube([77,36.5,52],center=true);
      p108f_knee_pocket();
      for(p=[[242,131],[242,164],[304,128],[280,166]])p108f_yhole([p[0],0,p[1]]);
    }
    translate([275.5,s*50.25,146])cube([100,100,80],center=true);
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
        for(c=[58,63])translate(p108f_dd(c)+[0,0,-24.1])cylinder(d=50,h=8,center=true);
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
  }
}

module p108f_nut_trunnion(){
  difference(){
    union(){
      translate([0,0,-6.1])cube([32,38,8],center=true);
      for(v=[-16.8,16.8])translate([0,v,0])rotate([90,0,0])cylinder(d=14,h=4,center=true);
    }
    translate([0,0,-15])cylinder(d=10.6,h=30);
    for(a=[0:90:270])translate([8*cos(a),8*sin(a),-15])cylinder(d=3.6,h=20);
    for(v=[-16.8,16.8])p108f_yhole([0,v,0],4.6,5);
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
      hull(){translate([-14,-194,68])cube([28,28,4]);translate([0,-180,94])sphere(d=24);}
      for(y=[-200.8,-159.2]){
        translate([0,y,101])cube([24,4,18],center=true);
        translate([0,y,110])rotate([90,0,0])cylinder(d=20,h=4,center=true);
      }
    }
    for(x=[-13,13],y=[-193,-167])translate([x,y,59])cylinder(d=4.6,h=10);
    for(y=[-200.8,-159.2])p108f_yhole([0,y,110],4.6,6);
    // Open top/side envelope for the rotating Ø22 G14 flange.
    translate([0,-180,111])cube([24,38,26],center=true);
  }
}

// Fixed pivot cassette: the Ø34 boss and 608ZZ sit inboard of each cheek.
// This is the only viable side of the joint: the drive wheel starts at
// |Y|=255.5, leaving too little room for bearing + encoder outboard.
module p108f_fixed_cassette(side=1){
  yc=side*227.5;
  difference(){
    union(){
      // Integrated spacer reaches the installed knee face at |Y|=211.6;
      // therefore the two existing M4 axes clamp real contacting faces.
      for(z=[80,114])p108e_yboss([258,side*206.8,z],30,9.6);
      hull(){p108e_yboss([258,side*202,80],30,10);p108e_yboss([320,side*228,105],28,10);}
      hull(){p108e_yboss([258,side*202,114],30,10);p108e_yboss([320,side*228,105],28,10);}
      hull(){p108e_yboss([320,side*228,105],28,10);p108e_yboss([P[0],yc,P[2]],34,9);}
    }
    for(z=[80,114])p108e_yboss([258,side*202,z],4.6,14);
    // 608ZZ press seat Ø22.2 x7.2 and M8 running/assembly axis.
    p108e_yboss([P[0],yc,P[2]],22.2,7.2);
    p108e_yboss([P[0],yc,P[2]],8.4,14);
    if(side>0)for(dx=[-8,8],dz=[-8,8])p108e_yboss([P[0]+dx,side*214,P[2]+dz],3.2,16);
  }
}

module p108f_as5600_mount(){
  difference(){
    union(){
      translate([-11.5,-11.5,0])cube([23,23,2.4]);
      for(x=[-8,8],y=[-8,8])translate([x,y,2.4])cylinder(d=7,h=2.6);
    }
    translate([0,0,-1])cylinder(d=15,h=7);
    for(x=[-8,8],y=[-8,8])translate([x,y,-1])cylinder(d=3.2,h=7);
  }
}
module p108f_magnet_cap(){
  difference(){
    cylinder(d=14,h=10);
    translate([0,0,7.9])cylinder(d=4.2,h=2.2);
    translate([0,0,-1])cylinder(d=8.2,h=7);
  }
}

// Purchased/reference hardware envelopes.
module p108f_608(){difference(){cylinder(d=22,h=7,center=true);cylinder(d=8.05,h=9,center=true);}}
module p108f_m8_shaft(side=1){
  // M8x45 shoulder stack: recessed head + cheek + 2.5 spacer + 608ZZ + collar.
  color([.72,.74,.76])p108e_yboss([P[0],side*226.5,P[2]],8,45);
  color([.55,.57,.60])p108e_yboss([P[0],side*246.0,P[2]],13,4);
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
  translate([0,0,-41])p108e_gt2_pulley(8);
  translate(p108f_dd(centres)+[0,0,-41])p108e_gt2_pulley(6);
  // Hardware envelope: exact pitch-centre distance, conservative belt skin.
  color([.1,.1,.1])translate([0,0,-36])linear_extrude(6,center=true)difference(){
    hull()for(p=[[0,0],p108f_dd(centres)])translate(p)circle(r=7.4);
    hull()for(p=[[0,0],p108f_dd(centres)])translate(p)circle(r=5.4);
  }
}

module p108f_pivot_assembly(a=angle){
  color([.13,.36,.66])for(s=[-1,1])p108f_fixed_cassette(s);
  color([.45,.47,.50])for(s=[-1,1])translate([P[0],s*227.5,P[2]])rotate([90,0,0])p108f_608();
  for(s=[-1,1])p108f_m8_shaft(s);
  // Board and magnet are on the +Y side but inward of the cheek/drive wheel.
  color([.12,.58,.28])translate([P[0],211.0,P[2]])rotate([-90,0,0])p108f_as5600_mount();
  translate([P[0],212.0,P[2]])rotate([-90,0,0])p108e_as5600_board();
  p108f_moving(a)color([.76,.18,.62])translate([0,214.5,0])rotate([-90,0,0])p108f_magnet_cap();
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
  p108f_moving(a)color([.68,.22,.74])p108f_nut_arm();
  p108f_screw_pose(a,p108f_gp(a)){
    color([.68,.22,.74])p108f_nut_trunnion();
    p108f_g14();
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
