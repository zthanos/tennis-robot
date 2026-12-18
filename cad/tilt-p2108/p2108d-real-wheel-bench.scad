// P2-108d — real-A1-wheel static bench revision (HOLD FOR PRINT REVIEW).
// Reuses only the P2-108c new-part modules; no archive or CONTEXT ONLY import.
// The A1 wheels are NEVER rotated on these PETG static adapters.
use <p2108c-bench.scad>

part="assembly";
angle=0;
explode=0;
$fn=64;

p108d_pivot=[387,0,51.837];
p108d_wheel_local=[55,129,0];
p108d_wheel_d=200;
p108d_wheel_w=50;
p108d_wheel_mass_g=754;
p108d_panel_x0=-25;
p108d_panel_x1=170;
p108d_panel_y=157;
p108d_panel_z=43;
p108d_panel_t=8;
p108d_motor_face_z=47;
p108d_gt2_teeth=160;
p108d_gt2_pitch=2;
p108d_pulley_teeth=20;
p108d_pulley_pitch_d=p108d_pulley_teeth*p108d_gt2_pitch/PI;
p108d_belt_pitch_length=p108d_gt2_teeth*p108d_gt2_pitch;
p108d_belt_centres=(p108d_belt_pitch_length-PI*p108d_pulley_pitch_d)/2;
assert(abs(p108d_belt_centres-140)<0.001);

function p108d_mv(a,p)=[p108d_pivot[0]+p[0]*cos(a)-p[2]*sin(a),p[1],p108d_pivot[2]+p[0]*sin(a)+p[2]*cos(a)];
module p108d_moving(a){translate(p108d_pivot)rotate([0,-a,0])children();}
module p108d_slot2d(pitch=12,d=4.6){hull(){translate([-pitch/2,0])circle(d=d);translate([pitch/2,0])circle(d=d);}}
module p108d_beam2d(a,b,w=12){hull(){translate(a)circle(d=w);translate(b)circle(d=w);}}

// Final-intent open deck, split at Y0 so every part fits a 250 mm bed.
// Print coordinates X=0..195, Y=0..157; installed X=-25..170.
module p108d_deck_half(upper=true,hand=1){
  difference(){
    linear_extrude(p108d_panel_t) union(){
      difference(){square([195,157]);translate([12,12])square([171,133]);}
      p108d_beam2d([8,8],[187,149],12);
      p108d_beam2d([8,149],[187,8],12);
      if(upper){
        // D5065 station at local [55,+/-129]: 3 mm body-to-edge datum.
        intersection(){translate([80,129])circle(d=58);square([195,157]);}
        p108d_beam2d([80,129],[187,149],12);
        p108d_beam2d([80,129],[8,149],12);
      }
      // Joiner and cheek lands.
      translate([15,0])square([165,18]);
      translate([0,40])square([22,100]);
    }
    if(upper){
      translate([80,129,-1])cylinder(d=12,h=10);
      for(a=[0:90:270])translate([80+15*cos(a),129+15*sin(a),-1])cylinder(d=4.6,h=10);
    }
    for(x=[25,65,105,145,175])translate([x,8,-1])cylinder(d=4.6,h=10);
    for(y=[52,92,132])translate([10,y,-1])cylinder(d=4.6,h=10);
  }
}

module p108d_deck_joiner(){
  difference(){cube([185,24,5]);for(x=[10,50,90,130,170],y=[6,18])translate([x,y,-1])cylinder(d=4.6,h=7);}
}

module p108d_frame_standoff(){
  // Printed flat; installed between lower/upper decks with through-M4.
  difference(){cube([70,18,14]);for(x=[7,63])translate([x,9,-1])cylinder(d=4.6,h=16);}
}

module p108d_cheek(hand=1){
  // XZ side frame, local datum pivot=[0,0]. The upper tongue at Z110 carries
  // the existing P2-108c moving-nut trunnion; stop and gas lands are new-part only.
  difference(){
    linear_extrude(10) union(){
      difference(){
        hull(){for(p=[[0,0],[0,110],[170,52],[170,-52],[-25,-52]])translate(p)circle(d=28);}
        hull(){translate([18,24])circle(d=34);translate([142,37])circle(d=40);translate([142,-30])circle(d=32);}
      }
      p108d_beam2d([0,0],[165,48],16);
      p108d_beam2d([0,0],[165,-48],16);
      p108d_beam2d([0,105],[165,48],16);
      // stop land at R90 and future gas-strut land at Y+170.
      translate([78,-16])square([40,32]);
      if(hand>0)translate([-4,70])square([32,36]);
    }
    translate([0,0,-1])cylinder(d=4.6,h=12);
    for(p=[[0,110],[90,-8],[90,8],[155,-43],[155,43],[-15,-43],[-15,43]])translate([p[0],p[1],-1])cylinder(d=4.6,h=12);
    if(hand>0)for(p=[[6,80],[18,96]])translate([p[0],p[1],-1])cylinder(d=4.6,h=12);
  }
}

// Hollow support-free D5065 stand-in. Print open body on bed; 45-degree
// internal roof closes at the mounting face, then the official D8x30 shaft.
module p108d_d5065_dummy(){
  difference(){
    union(){
      difference(){
        cylinder(d=50,h=43);
        union(){translate([0,0,-1])cylinder(d=44,h=22);translate([0,0,21])cylinder(d1=44,d2=.2,h=22);}
      }
      translate([0,0,43])cylinder(d1=50,d2=14,h=22);
      translate([0,0,65])intersection(){cylinder(d=8,h=30);translate([-8,-8,0])cube([11.5,16,30]);}
      // Continuous strap ring: positive retention without small isolated
      // slice islands. Two vertical tie holes remain accessible.
      difference(){
        union(){translate([0,0,11])cylinder(d1=50,d2=64,h=7);translate([0,0,18])cylinder(d=64,h=12);}
        translate([0,0,10])cylinder(d=44,h=21);
      }
    }
    for(a=[0:90:270])translate([15*cos(a),15*sin(a),54])cylinder(d=4.2,h=13);
    // tie-wrap/strap holes; ballast is forbidden until gas strut approval.
    for(x=[-26,26])translate([x,0,17])cylinder(d=4.6,h=14);
  }
}

// Static wheel flange derived from the P2-106c coupon. Four added M4 axes at
// 45 degrees connect only to the non-rotating bench spider.
module p108d_static_wheel_flange(){
  difference(){
    union(){cylinder(d=80,h=5);translate([0,0,5])cylinder(d=48,h=12.8);}
    translate([0,0,-1])cylinder(d=39.4,h=19);
    for(a=[0:90:270]){
      translate([29*cos(a),29*sin(a),-1])cylinder(d=6.6,h=7);
    }
    for(a=[45:90:315])translate([35*cos(a),35*sin(a),-1])cylinder(d=4.6,h=7);
  }
}

module p108d_adapter_spider(){
  difference(){
    union(){
      // D30.5 centre window lets the short clamp occupy the same axial
      // interval without stealing shaft engagement.
      linear_extrude(5)union(){circle(d=42);for(a=[45:90:315])p108d_beam2d([0,0],[35*cos(a),35*sin(a)],10);}
      for(a=[45:90:315])translate([35*cos(a),35*sin(a),5])cylinder(d=10,h=12.8);
    }
    translate([0,0,-1])cylinder(d=30.5,h=7);
    for(a=[45:90:315])translate([35*cos(a),35*sin(a),-1])cylinder(d=4.6,h=20);
  }
}

// Static-only short D-clamp: 8.8 mm available above the measured hub. It is
// deliberately not the 21.5 mm rotating P2-106c coupon and cannot be promoted.
module p108d_short_dclamp(){
  difference(){
    union(){cylinder(d=28,h=8.8);translate([8,0,4.4])cube([18,30,8.8],center=true);}
    translate([0,0,-1])intersection(){cylinder(d=8.3,h=11);translate([-9,-9,-1])cube([12.65,18,13]);}
    translate([3.55,-.7,-1])cube([24,1.4,11]);
    for(z=[2.5,6.3])translate([11,0,z])rotate([90,0,0])cylinder(d=4.6,h=34,center=true);
  }
}

module p108d_motor_ballast_cage(){
  // Future-only, after gas strut: straps up to 450 g at each D5065 position.
  difference(){
    union(){difference(){cylinder(d=66,h=18);translate([0,0,-1])cylinder(d=51,h=20);}for(a=[0,180])rotate([0,0,a])translate([30,0,9])cube([12,28,18],center=true);}
    for(a=[0,180])rotate([0,0,a])translate([31,0,9])rotate([90,0,0])cylinder(d=5,h=34,center=true);
  }
}

// Full actuator stack ------------------------------------------------------
// Local actuator coordinates: +Z is the Tr8/FIT shaft direction; +X is the
// pulley-centre line. Dimensions marked FIT-CHECK are conservative envelopes.
module p108d_capsule2d(a,b,r){hull(){translate(a)circle(r=r);translate(b)circle(r=r);}}

module p108d_gt2_pulley(bore=8){
  // 20T pitch diameter 12.732 mm; flange OD/width remain FIT-CHECK.
  difference(){
    union(){cylinder(d=16,h=1.5);translate([0,0,1.5])cylinder(d=13.2,h=7);translate([0,0,8.5])cylinder(d=16,h=1.5);}
    translate([0,0,-1])cylinder(d=bore+.3,h=12);
    translate([4.7,0,5])rotate([0,90,0])cylinder(d=3.2,h=8,center=true);
  }
}

module p108d_gt2_belt(){
  // Closed GT2-160: 160 teeth x 2 mm = 320 mm pitch length.
  color([.12,.12,.13])linear_extrude(6,center=true)difference(){
    p108d_capsule2d([0,0],[p108d_belt_centres,0],p108d_pulley_pitch_d/2+1.0);
    p108d_capsule2d([0,0],[p108d_belt_centres,0],p108d_pulley_pitch_d/2-1.0);
  }
}

module p108d_fit0186_model(){
  // FIT-CHECK segmentation until user dimensions: total package 70 mm,
  // gearbox/body OD37/35, official D6 output and nominal six-hole PCD31.
  color([.56,.58,.61])translate([0,0,-70])cylinder(d=35,h=47);
  color([.25,.27,.29])translate([0,0,-23])cylinder(d=37,h=23);
  color([.70,.72,.74])translate([0,0,0])intersection(){
    cylinder(d=6,h=15);translate([-6,-6,0])cube([10.5,12,15]);
  }
  color([.75,.75,.77])for(a=[0:60:300])translate([15.5*cos(a),15.5*sin(a),-3])cylinder(d=3,h=3);
}

module p108d_kfl08_model(){
  // FIT-CHECK envelope; bore axis local Z, assumed mounting pitch 48 mm.
  color([.42,.45,.48])difference(){
    union(){translate([0,0,-13])cube([62,38,12],center=true);translate([0,0,-7])cylinder(d=38,h=26,center=true);}
    cylinder(d=8.3,h=34,center=true);
    for(x=[-24,24])translate([x,0,-20])linear_extrude(16)p108d_slot2d(4,7);
  }
}

module p108d_tr8_nut_model(){
  // G14 flange/hole pattern remains FIT-CHECK.
  color([.72,.58,.16])difference(){
    union(){cylinder(d=22,h=8,center=true);translate([0,0,7])cylinder(d=14,h=14,center=true);}
    cylinder(d=8.5,h=24,center=true);
    for(x=[-8,8],y=[-8,8])translate([x,y,0])cylinder(d=3.4,h=12,center=true);
  }
}

module p108d_actuator_carrier(){
  // Printed flat. Six motor-face slots provide 137..143 mm centres.
  difference(){
    linear_extrude(10)union(){
      p108d_capsule2d([0,0],[p108d_belt_centres,0],20);
      translate([-35,-20])square([210,40]);
    }
    translate([0,0,-1])cylinder(d=28,h=12);
    for(x=[-24,24])translate([x,0,-1])linear_extrude(12)p108d_slot2d(4,7);
    translate([p108d_belt_centres,0,-1])cylinder(d=10,h=12);
    for(a=[0:60:300])hull()for(dx=[-3,3])
      translate([p108d_belt_centres+dx+15.5*cos(a),15.5*sin(a),-1])cylinder(d=3.4,h=12);
    for(x=[-30,170],y=[-14,14])translate([x,y,-1])cylinder(d=4.6,h=12);
  }
}

module p108d_belt_guard(){
  // Separate open-bottom cover; 3 mm radial/axial clearance around belt.
  difference(){
    linear_extrude(16)offset(r=5)p108d_capsule2d([0,0],[p108d_belt_centres,0],11);
    translate([0,0,-1])linear_extrude(14)offset(r=2)p108d_capsule2d([0,0],[p108d_belt_centres,0],9);
    for(x=[-22,p108d_belt_centres+22],y=[-24,24])translate([x,y,-1])cylinder(d=4.6,h=20);
  }
}

module p108d_thrust_stack(){
  // Two-direction axial retention: shaft collar + thrust washer each side of
  // the KFL08 bearing. Collar/set-screw details remain FIT-CHECK.
  color([.68,.70,.72])for(z=[-22,10]){
    translate([0,0,z])difference(){cylinder(d=18,h=8);translate([0,0,-1])cylinder(d=8.2,h=10);}
    translate([0,0,z+(z<0?8:-2)])difference(){cylinder(d=22,h=2);translate([0,0,-1])cylinder(d=8.3,h=4);}
  }
}

module p108d_actuator_local(nut_distance=140,e=0){
  color([.18,.40,.66])translate([0,-e*55,-34])p108d_actuator_carrier();
  translate([0,-e*35,0])p108d_kfl08_model();
  translate([0,-e*25,0])p108d_thrust_stack();
  color([.72,.74,.76])translate([0,-e*15,-30])cylinder(d=8,h=230);
  translate([0,e*5,0]){
    color([.28,.30,.33])translate([0,0,-5])p108d_gt2_pulley(8);
    translate([p108d_belt_centres,0,-5])p108d_gt2_pulley(6);
    p108d_gt2_belt();
  }
  translate([p108d_belt_centres,e*25,-15])p108d_fit0186_model();
  translate([0,-e*15,nut_distance])p108d_tr8_nut_model();
  color([.20,.42,.68,.38])translate([0,e*55,-8])p108d_belt_guard();
}

module p108d_actuator_transform(a){
  n=p108d_mv(a,[0,-180,110]);b=[260,-180,220];u=(n-b)/norm(n-b);q=[-u[2],0,u[0]];
  multmatrix([[q[0],0,u[0],b[0]],[0,-1,0,b[1]],[q[2],0,u[2],b[2]],[0,0,0,1]])children();
}

// Installed review geometry ------------------------------------------------
module p108d_wheel(side=1){
  color([.08,.08,.09])translate([55,side*129,0])cylinder(d=200,h=50,center=true);
  color([.82,.48,.12])translate([55,side*129,25])p108d_static_wheel_flange();
  color([.22,.55,.82])translate([55,side*129,42.8])rotate([180,0,0])p108d_adapter_spider();
  color([.72,.28,.18])translate([55,side*129,38.2])p108d_short_dclamp();
  color([.38,.42,.48])translate([55,side*129,112])rotate([180,0,0])p108d_d5065_dummy();
}
module p108d_decks(){
  for(side=[-1,1]){
    color([.86,.45,.10])translate([-25,0,39])if(side>0)p108d_deck_half(true,side);else mirror([0,1,0])p108d_deck_half(true,side);
    color([.72,.34,.08])translate([-25,0,-47])if(side>0)p108d_deck_half(false,side);else mirror([0,1,0])p108d_deck_half(false,side);
  }
  color([.28,.48,.72])for(z=[34,-52])translate([-20,-12,z])p108d_deck_joiner();
  color([.2,.52,.7])for(x=[-15,155],y=[-145,145])translate([x,y,-35])rotate([0,-90,0])p108d_frame_standoff();
}
module p108d_cheeks(){
  color([.18,.42,.72]) {
    translate([0,175,0]) rotate([90,0,0]) p108d_cheek(1);
    translate([0,-175,0]) rotate([-90,0,0]) mirror([0,1,0]) p108d_cheek(-1);
  }
}
module p108d_fixed_cassette(){color([.15,.36,.65])for(s=[-1,1]){sy=s*202;hull(){yh([258,sy,80],30,10);yh([258,sy,114],30,10);yh([387,s*180,51.837],34,10);}}}
module p108d_actuator(a,e=0){n=p108d_mv(a,[0,-180,110]);b=[260,-180,220];p108d_actuator_transform(a)p108d_actuator_local(norm(n-b),e);}
module p108d_module(a=angle,e=explode){
  p108d_moving(a){
    translate([0,0,e*0])p108d_decks();
    translate([0,0,e*20])p108d_cheeks();
    translate([0,0,e*40])p108d_wheel(-1);
    translate([0,0,e*70])p108d_wheel(1);
    // Gas-strut land marker Y+170; no strut purchased/installed.
    color([.75,.25,.75])translate([0,170,88])rotate([90,0,0])cylinder(d=18,h=10,center=true);
  }
  p108d_fixed_cassette();p108d_actuator(a,e);
  stops_installed();sensors_installed(a);
}

if(part=="deck_upper_L")p108d_deck_half(true,-1);
else if(part=="deck_upper_R")p108d_deck_half(true,1);
else if(part=="deck_lower_L")p108d_deck_half(false,-1);
else if(part=="deck_lower_R")p108d_deck_half(false,1);
else if(part=="deck_joiner")p108d_deck_joiner();
else if(part=="frame_standoff")p108d_frame_standoff();
else if(part=="cheek_L")p108d_cheek(-1);
else if(part=="cheek_R")p108d_cheek(1);
else if(part=="d5065_dummy")p108d_d5065_dummy();
else if(part=="static_wheel_flange")p108d_static_wheel_flange();
else if(part=="adapter_spider")p108d_adapter_spider();
else if(part=="short_dclamp")p108d_short_dclamp();
else if(part=="motor_ballast_cage")p108d_motor_ballast_cage();
else if(part=="actuator_carrier")p108d_actuator_carrier();
else if(part=="belt_guard")translate([0,0,16])rotate([180,0,0])p108d_belt_guard();
else if(part=="assembly")p108d_module(angle,explode);
else assert(false,str("unknown P2-108d part: ",part));
