// P2-108c — full no-purchase bench tilt CAD (HOLD FOR PRINT REVIEW).
// Standalone active source: no archive, CONTEXT ONLY, or P2-93g candidate imports.
// Units mm.  Printed interfaces already frozen by P2-108b coupons 2026-12-18.

part = "assembly";
angle = 0;
$fn = 48;

pivot = [387,0,51.837];
arch_x = 258;
arch_z = [80,114];
arch_y = 221.6;
hole_m4 = 4.6;
fixed_anchor = [260,-180,220];
moving_anchor = [0,-180,110];
dummy_com = [-174.8,0,105.5];
dummy_mass = 1.90;
stop_r = 90;

function mv(a,p) = [pivot[0]+p[0]*cos(a)-p[2]*sin(a),p[1],pivot[2]+p[0]*sin(a)+p[2]*cos(a)];
function sub(a,b) = [for(i=[0:2]) a[i]-b[i]];
function norm(v) = sqrt(v*v);
function unit(v) = v/norm(v);
function axis(a) = unit(sub(mv(a,moving_anchor),fixed_anchor));

module moving_pose(a) { translate(pivot) rotate([0,-a,0]) children(); }
module capsule(a,b,d) { hull(){translate(a)sphere(d=d);translate(b)sphere(d=d);} }
module yh(p,d=4.6,l=20){translate(p)rotate([90,0,0])cylinder(d=d,h=l,center=true);}
module slot2d(pitch=12,d=4.6){hull(){translate([-pitch/2,0])circle(d=d);translate([pitch/2,0])circle(d=d);}}

// Print-pose parts ---------------------------------------------------------
module cassette_plate(hand=1) {
  // Flat print. Two confirmed arch holes carry load to the frozen knee; the
  // third hole is the new cassette pivot and changes no printed arch part.
  difference(){
    linear_extrude(10) hull(){
      for(p=[[0,0],[0,34],[129,-28.163]]) translate(p) circle(d=p==[129,-28.163]?34:30);
    }
    for(p=[[0,0],[0,34],[129,-28.163]]) translate([p[0],p[1],-1]) cylinder(d=hole_m4,h=12);
    // Two new-part-only stop attachment holes.
    for(p=[[102,-4],[117,9]]) translate([p[0],p[1],-1]) cylinder(d=hole_m4,h=12);
  }
}

module arch_spacer(){difference(){cylinder(d=18,h=14);translate([0,0,-1])cylinder(d=hole_m4,h=16);}}

module pivot_half(hand=1){
  // Half cross-member; two halves splice at Y0 and reach the M4 pivots Y±180.
  difference(){
    linear_extrude(12) hull(){translate([0,0])circle(d=30);translate([174,0])circle(d=30);}
    translate([174,0,-1])cylinder(d=hole_m4,h=14);
    for(x=[12,32,76,122]) translate([x,0,-1]) cylinder(d=hole_m4,h=14);
  }
}

module dummy_side_arm(){
  difference(){
    linear_extrude(10) hull(){circle(d=34);translate([-205,105])circle(d=34);}
    translate([0,0,-1])cylinder(d=hole_m4,h=12);
    for(p=[[-178,91],[-205,105]])translate([p[0],p[1],-1])cylinder(d=hole_m4,h=12);
  }
}

module ballast_beam(){
  difference(){
    union(){translate([-115,-12,0])cube([230,24,18]);for(x=[-82,82])translate([x,0,9])cube([42,38,18],center=true);}
    for(x=[-82,82],y=[-10,10])translate([x,y,-1])cylinder(d=hole_m4,h=20);
    // central safety-rope eye
    translate([0,0,-1])cylinder(d=10,h=20);
  }
}

module ballast_cradle(){
  // Base plus low retaining walls; two 8 mm strap/tie-wrap windows per cage.
  difference(){
    union(){cube([90,58,5]);cube([5,58,28]);translate([85,0,0])cube([5,58,28]);
      cube([90,5,20]);translate([0,53,0])cube([90,5,20]);}
    for(x=[18,72])translate([x,-1,9])cube([8,60,10]);
    for(x=[23,67])translate([x,29,-1])cylinder(d=hole_m4,h=7);
  }
}

module nut_carriage(){
  // G14 remains FIT-CHECK: 18 mm adjustment and clamp slots avoid claiming
  // unmeasured flange dimensions as datums.
  difference(){
    union(){translate([-31,-24,0])cube([62,48,10]);translate([-16,-22,10])cube([32,44,22]);}
    translate([0,0,-1])cylinder(d=12,h=35);
    for(y=[-15,15])translate([0,y,-1])linear_extrude(12)slot2d(18,4.6);
    for(x=[-22,22])translate([x,0,-1])cylinder(d=hole_m4,h=12);
  }
}

module actuator_trunnion(){
  // Rotating fixed-end carrier. KFL08 and FIT0186 use adjustable slots until
  // their already-delivered hardware is measured/dry-fitted.
  difference(){
    union(){translate([-62,-44,0])cube([124,88,10]);translate([-62,-44,10])cube([10,88,26]);}
    translate([-57,0,23])rotate([0,90,0])cylinder(d=hole_m4,h=14,center=true);
    // nominal KFL08 seat: 36..48 mm adjustable pitch
    for(y=[-18,18])translate([0,y,-1])linear_extrude(12)slot2d(12,5.5);
    translate([0,0,-1])cylinder(d=18,h=12);
    // motor clamp/base slots
    for(x=[-42,42],y=[-30,30])translate([x,y,-1])linear_extrude(12)slot2d(10,4.6);
  }
}

module fit0186_clamp(){
  difference(){
    union(){translate([-27,-23,0])cube([54,46,12]);translate([0,0,12])cylinder(d=46,h=18);}
    translate([0,0,10])cylinder(d=37.6,h=22);
    translate([-24,0,12])cube([48,3,20]);
    for(x=[-20,20])translate([x,0,-1])cylinder(d=hole_m4,h=14);
  }
}

module stop_fixed(hand=1){
  difference(){
    union(){translate([-24,-15,0])cube([48,30,8]);hull(){translate([-9,-12,8])cube([18,24,2]);translate([1,-12,24])cube([12,24,2]);}}
    for(x=[-13,13])translate([x,0,-1])cylinder(d=hole_m4,h=10);
  }
}
module stop_striker(){
  difference(){union(){translate([-24,-15,0])cube([48,30,8]);hull(){translate([-9,-12,8])cube([18,24,2]);translate([-13,-12,24])cube([12,24,2]);}}
    for(x=[-13,13])translate([x,0,-1])cylinder(d=hole_m4,h=10);}
}

module switch_mount(){
  // G19 FIT-CHECK: long slots accept the measured switch after review.
  difference(){union(){cube([42,24,5]);translate([0,0,5])cube([5,24,22]);}
    for(y=[7,17])translate([21,y,-1])linear_extrude(7)slot2d(18,3.2);}
}
module as5600_mount(){
  difference(){union(){cube([40,34,5]);translate([0,0,5])cube([5,34,28]);}
    translate([2.5,17,19])rotate([0,90,0])cylinder(d=16,h=7,center=true);
    for(y=[8,26])translate([22,y,-1])linear_extrude(7)slot2d(14,3.2);}
}
module magnet_cap(){difference(){cylinder(d=18,h=8);translate([0,0,4])cylinder(d=6.2,h=5);translate([0,0,-1])cylinder(d=hole_m4,h=10);}}

// Installed preview --------------------------------------------------------
module arch_context(){color([.14,.16,.2,.4])for(s=[-1,1]){
  translate([258,s*arch_y,97])cube([30,36.8,60],center=true);
  capsule([258,s*arch_y,105],[390,s*arch_y,245],20);
  for(z=arch_z)color("silver")yh([arch_x,s*arch_y,z],4,44);
}}
module basket_context(){color([.4,.7,.9,.13])hull(){translate([-120,0,250.5])cube([1,344,249],center=true);translate([225,0,174.75])cube([1,250,150.5],center=true);}}
module wheels_context(){color([.05,.05,.06,.18])for(x=[-65,300],y=[-297,297])translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);}

module cassette_installed(){color([.18,.42,.72])for(s=[-1,1]){
  sy=s*202; hull(){yh([arch_x,sy,80],30,10);yh([arch_x,sy,114],30,10);yh([pivot[0],s*180,pivot[2]],34,10);}
  for(z=arch_z)capsule([arch_x,sy,z],[arch_x,s*214,z],18);
}}
module dummy_installed(a){moving_pose(a){color([.86,.46,.1]){
  capsule([0,-180,0],[0,180,0],18);for(y=[-110,110])capsule([0,y,0],[-205,y,105],18);capsule([-205,-115,105],[-205,115,105],18);
  for(y=[-80,80])translate([-175,y,125])cube([90,58,45],center=true);
  }color("white")translate(dummy_com)sphere(d=12);color("gold")translate(moving_anchor)rotate([90,0,0])cylinder(d=22,h=38,center=true);
  color("red")translate([stop_r,178,0])cube([28,20,28],center=true);
}}
module actuator_installed(a){n=mv(a,moving_anchor);u=axis(a);q=[-u[2],0,u[0]];mo=q*33.17+[0,20,0];
  color("silver")capsule(fixed_anchor-u*35,fixed_anchor+u*165,8);
  color([.22,.22,.25])capsule(fixed_anchor+mo-u*20,fixed_anchor+mo+u*67,37);
  color([.15,.38,.58])translate(fixed_anchor-u*17.5)sphere(d=48);
  color([.75,.58,.1])capsule(n-u*12,n+u*18,22);
}
module stops_installed(){color([.25,.65,.25])for(sa=[-3,20])moving_pose(sa)translate([stop_r+12,178,0])cube([14,30,38],center=true);}
module sensors_installed(a){color("yellow")for(sa=[-2,19])moving_pose(sa)translate([stop_r+23,166,0])cube([24,12,8],center=true);
 color([.1,.55,.2])translate([pivot[0],-188,pivot[2]])rotate([90,0,0])cube([30,30,5],center=true);
 moving_pose(a)color("magenta")translate([0,-184,0])rotate([90,0,0])cylinder(d=6,h=3,center=true);}
module future_gas(a){color([.7,.3,.75,.22])capsule([260,170,220],mv(a,[0,170,110]),24);}

module assembly(){basket_context();wheels_context();arch_context();cassette_installed();dummy_installed(angle);actuator_installed(angle);stops_installed();sensors_installed(angle);future_gas(angle);}

if(part=="cassette_plate_L")cassette_plate(-1);
else if(part=="cassette_plate_R")cassette_plate(1);
else if(part=="arch_spacer")arch_spacer();
else if(part=="pivot_half_L")pivot_half(-1);
else if(part=="pivot_half_R")pivot_half(1);
else if(part=="dummy_side_arm")dummy_side_arm();
else if(part=="ballast_beam")ballast_beam();
else if(part=="ballast_cradle")ballast_cradle();
else if(part=="nut_carriage")nut_carriage();
else if(part=="actuator_trunnion")actuator_trunnion();
else if(part=="fit0186_clamp")fit0186_clamp();
else if(part=="stop_fixed_low")stop_fixed(-1);
else if(part=="stop_fixed_high")stop_fixed(1);
else if(part=="stop_striker")stop_striker();
else if(part=="switch_mount")switch_mount();
else if(part=="as5600_mount")as5600_mount();
else if(part=="magnet_cap")magnet_cap();
else if(part=="assembly")assembly();
else assert(false,str("unknown P2-108c part: ",part));
