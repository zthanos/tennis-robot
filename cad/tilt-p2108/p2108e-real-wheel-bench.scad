// P2-108e — corrected real-A1-wheel static bench (HOLD FOR PRINT REVIEW).
// New parts only.  No existing robot/chassis hole is added or changed.
// The A1 wheels remain static on PETG review adapters; never rotate them.
use <p2108d-real-wheel-bench.scad>

part="assembly";
angle=0;
explode=0;
$fn=64;

p108e_pivot=[387,0,51.837];
p108e_wheel_d=200;
p108e_wheel_y=129;
p108e_wheel_half=100;
p108e_cheek_inner_y=234;             // 129 + 100 + required 5 mm
p108e_cheek_t=10;
p108e_cheek_origin_y=244;            // installed plate spans 234..244
p108e_panel_x0=-25;
p108e_panel_x1=170;
p108e_panel_y=234;                   // ends at cheek inner face; <=250 mm bed
p108e_panel_t=8;
p108e_belt_pitch_length=160;          // 160-2GT = 160 mm = 80 teeth
p108e_gt2_teeth=80;
p108e_pulley_teeth=20;
p108e_pulley_pitch_d=p108e_pulley_teeth*2/PI;
p108e_belt_nominal_c=(p108e_belt_pitch_length-PI*p108e_pulley_pitch_d)/2;
p108e_belt_c_min=58;
p108e_belt_c_max=63;
p108e_belt_c=60;
p108e_ball_d=66;
p108e_guide_throat=[109,38];          // inner opening 71 mm with 5 mm plates
p108e_guide_entry=[309,175];          // inner capture width 345 mm
p108e_guide_h=62;                    // top is coplanar with upper-deck underside
p108e_guide_t=5;

assert(p108e_gt2_teeth==80);
assert(abs(p108e_belt_nominal_c-60)<0.001);
assert(p108e_belt_c>=p108e_belt_c_min && p108e_belt_c<=p108e_belt_c_max);
assert(p108e_cheek_inner_y-(p108e_wheel_y+p108e_wheel_half)>=5);

function p108e_mv(a,p)=[p108e_pivot[0]+p[0]*cos(a)-p[2]*sin(a),p[1],
  p108e_pivot[2]+p[0]*sin(a)+p[2]*cos(a)];
module p108e_moving(a){translate(p108e_pivot)rotate([0,-a,0])children();}
module p108e_slot2d(length=12,d=4.6){hull(){translate([-length/2,0])circle(d=d);translate([length/2,0])circle(d=d);}}
module p108e_beam2d(a,b,w=12){hull(){translate(a)circle(d=w);translate(b)circle(d=w);}}

// Split open deck.  Existing P2-108d hole families are retained in count and
// purpose; their new-part coordinates follow the corrected contact lands.
module p108e_deck_half(upper=true,hand=1){
  difference(){
    linear_extrude(p108e_panel_t) union(){
      difference(){square([195,p108e_panel_y]);translate([12,12])square([171,p108e_panel_y-24]);}
      p108e_beam2d([8,8],[187,p108e_panel_y-8],12);
      p108e_beam2d([8,p108e_panel_y-8],[187,8],12);
      // Wheel/motor face station remains at installed X55,Y+/-129.
      if(upper){
        intersection(){translate([80,p108e_wheel_y])circle(d=58);square([195,p108e_panel_y]);}
        p108e_beam2d([80,p108e_wheel_y],[187,p108e_panel_y-8],12);
        p108e_beam2d([80,p108e_wheel_y],[8,p108e_panel_y-8],12);
      }
      // Centre joiner and full-width cheek/standoff contact lands.
      translate([15,0])square([165,18]);
      translate([0,p108e_panel_y-20])square([195,20]);
      for(p=[[10,30],[180,30],[10,210],[180,210]])translate(p)circle(d=22);
    }
    if(upper){
      translate([80,p108e_wheel_y,-1])cylinder(d=12,h=10);
      for(a=[0:90:270])translate([80+15*cos(a),p108e_wheel_y+15*sin(a),-1])cylinder(d=4.6,h=10);
      // Open relief into the lattice void for the Tr8 swept envelope at +20.
      hull()for(y=[160,180])translate([55,y,-1])cylinder(d=12,h=10);
    }
    // Central through-corridor: ball D66 plus 7 mm total lateral allowance.
    // Each half begins at |Y|=40; no deck or centre joiner crosses the path.
    translate([-1,-1,-1])cube([197,41,12]);
    for(x=[25,65,105,145,175])translate([x,8,-1])cylinder(d=4.6,h=10);
    // Two cheek-flange bolts plus four deck-to-standoff through axes.
    for(x=[18,177])translate([x,p108e_panel_y-10,-1])cylinder(d=4.6,h=10);
    for(p=[[10,30],[180,30],[10,210],[180,210]])translate([p[0],p[1],-1])cylinder(d=4.6,h=10);
  }
}

module p108e_frame_standoff(){
  // Exact installed height: raised lower-deck top -27 to upper underside +39.
  // Printed horizontally; through-M4 joins both contacted deck lands.
  difference(){
    translate([0,-9,0])cube([79,18,14]);
    for(x=[7,72])translate([x,0,-1])cylinder(d=4.6,h=16);
  }
}

module p108e_cheek(hand=1){
  // Canonical XY is installed XZ; local +Z points inward after installation.
  // Horizontal flanges contact deck faces at Z +/-39 without volume overlap.
  difference(){
    union(){
      linear_extrude(p108e_cheek_t) union(){
        difference(){
          hull(){for(p=[[0,0],[0,110],[170,52],[170,-52],[-25,-52]])translate(p)circle(d=28);}
          hull(){translate([18,24])circle(d=34);translate([142,37])circle(d=40);translate([142,-30])circle(d=32);}
        }
        p108e_beam2d([0,0],[165,48],16);
        p108e_beam2d([0,0],[165,-48],16);
        p108e_beam2d([0,105],[165,48],16);
        translate([78,-16])square([40,32]);
        if(hand>0)translate([-4,70])square([32,36]);
      }
      // Inward 10 mm L-feet: upper sits below Z39; lower above Z-39.
      for(y0=[48,-39])translate([-25,y0,p108e_cheek_t])cube([195,4,10]);
    }
    translate([0,0,-1])cylinder(d=4.6,h=12);
    for(p=[[0,110],[90,-8],[90,8],[155,-43],[155,43],[-15,-43],[-15,43]])
      translate([p[0],p[1],-1])cylinder(d=4.6,h=12);
    if(hand>0)for(p=[[6,80],[18,96]])translate([p[0],p[1],-1])cylinder(d=4.6,h=12);
    // Vertical bolts through the two deck lands, reused by both L-feet.
    for(x=[-7,152],z0=[48,-39])translate([x,z0-1,15])rotate([-90,0,0])cylinder(d=4.6,h=6);
  }
}

module p108e_static_wheel_flange(){
  // P2-106d measurements propagated into the HOLD bench: socket D40.4 and
  // four radial D6.6 slots spanning PCD58..62.
  difference(){
    union(){cylinder(d=82,h=5);translate([0,0,5])cylinder(d=49,h=12.8);}
    translate([0,0,-1])cylinder(d=40.4,h=20);
    for(a=[0:90:270])rotate([0,0,a])hull()
      for(r=[29,31])translate([r,0,-1])cylinder(d=6.6,h=7);
    for(a=[45:90:315])translate([35*cos(a),35*sin(a),-1])cylinder(d=4.6,h=7);
  }
}

module p108e_adapter_spider(){
  // D48 centre window clears the short clamp completely; four independent
  // M4 bosses carry the static load to the flange at radius35.
  difference(){
    union(){
      linear_extrude(5)for(a=[45:90:315])p108e_beam2d([24*cos(a),24*sin(a)],[35*cos(a),35*sin(a)],10);
      for(a=[45:90:315])translate([35*cos(a),35*sin(a),5])cylinder(d=10,h=12.8);
    }
    translate([0,0,-1])cylinder(d=48,h=20);
    for(a=[45:90:315])translate([35*cos(a),35*sin(a),-1])cylinder(d=4.6,h=20);
  }
}

// Measured actuator hardware ------------------------------------------------
module p108e_gt2_pulley(bore=8){p108d_gt2_pulley(bore);}
module p108e_gt2_belt(){
  color([.12,.12,.13])linear_extrude(6,center=true)difference(){
    hull(){for(x=[0,p108e_belt_c])translate([x,0])circle(r=p108e_pulley_pitch_d/2+1);}
    hull(){for(x=[0,p108e_belt_c])translate([x,0])circle(r=p108e_pulley_pitch_d/2-1);}
  }
}
module p108e_kfl08_model(){
  // Measured: hole centres 36, holes about 6, total axial thickness 12.
  color([.42,.45,.48])difference(){
    union(){translate([0,0,-6])cube([52,32,12],center=true);translate([0,0,-6])cylinder(d=32,h=12,center=true);}
    cylinder(d=8.3,h=16,center=true);
    for(x=[-18,18])translate([x,0,-8])cylinder(d=6,h=16);
  }
}
module p108e_thrust_stack(){
  // Measured KFL axial faces -12/0. Washers seat on each face; collars sit
  // outside them. The upper pulley begins at Z2, after the upper washer.
  color([.68,.70,.72]){
    for(z=[-22,12])translate([0,0,z])difference(){cylinder(d=18,h=8);translate([0,0,-1])cylinder(d=8.2,h=10);}
    for(z=[-14,0])translate([0,0,z])difference(){cylinder(d=22,h=2);translate([0,0,-1])cylinder(d=8.3,h=4);}
  }
}
module p108e_tr8_nut_model(){
  // Measured anti-backlash G14: OD22 flange, OD10.2 body, L15, 4xD3.5 PCD16.
  color([.72,.58,.16])difference(){
    union(){cylinder(d=22,h=3.5);translate([0,0,3.5])cylinder(d=10.2,h=11.5);translate([0,0,10])cylinder(d=15,h=5);}
    cylinder(d=8.5,h=17);
    for(a=[0:90:270])translate([8*cos(a),8*sin(a),-1])cylinder(d=3.5,h=6);
  }
  color([.68,.68,.70])translate([0,0,8])difference(){cylinder(d=13,h=5);cylinder(d=10.5,h=6);}
}
module p108e_switch_model(){
  // V-type 27.8x15.9x10.3, diagonal two-hole pattern 22.2, D3.1.
  color([.18,.18,.2])difference(){
    cube([27.8,10.3,15.9],center=true);
    for(s=[-1,1])translate([s*11.1,0,s*5.2])rotate([90,0,0])cylinder(d=3.1,h=12,center=true);
  }
  color([.72,.72,.74])translate([9,0,11])rotate([0,25,0])cube([24,1.2,4],center=true);
}
module p108e_as5600_board(){
  color([.92,.92,.88])difference(){
    cube([23,23,1.6],center=true);
    for(x=[-8,8],y=[-8,8])translate([x,y,0])cylinder(d=3,h=3,center=true);
  }
  color([.12,.12,.14])translate([0,0,1.3])cube([5,6,1],center=true);
}
module p108e_magnet_cap(){
  // Measured diametric magnet D4x2; 1.5 nominal chip gap, adjustable .5..2.5.
  difference(){cylinder(d=14,h=6);translate([0,0,4])cylinder(d=4.2,h=2.2);translate([0,0,-1])cylinder(d=4.6,h=8);}
}
module p108e_as5600_mount(){
  difference(){
    union(){cube([23,23,4]);for(x=[3.5,19.5],y=[3.5,19.5])translate([x,y,4])cylinder(d=7,h=5);}
    for(x=[3.5,19.5],y=[3.5,19.5])translate([x,y,-1])cylinder(d=3,h=11);
    // Existing pivot-axis attachment; no new robot hole.
    translate([11.5,11.5,-1])cylinder(d=4.6,h=11);
  }
}
module p108e_actuator_carrier(){
  // Slots sweep motor face through 58..63 mm centre distance.
  difference(){
    linear_extrude(10)union(){
      hull(){translate([0,0])circle(r=25);translate([p108e_belt_c,0])circle(r=25);}
      translate([-28,-25])square([116,50]);
    }
    translate([0,0,-1])cylinder(d=28,h=12);
    for(x=[-18,18])translate([x,0,-1])cylinder(d=6,h=12);
    // FIT0186 bore D6; six original face axes PCD31, slotted +/-2.5 mm.
    hull()for(dx=[p108e_belt_c_min,p108e_belt_c_max])translate([dx,0,-1])cylinder(d=37.6,h=12);
    for(a=[0:60:300])hull()for(c=[p108e_belt_c_min,p108e_belt_c_max])
      translate([c+15.5*cos(a),15.5*sin(a),-1])cylinder(d=3.4,h=12);
    for(x=[-22,82],y=[-18,18])translate([x,y,-1])cylinder(d=4.6,h=12);
  }
}
module p108e_belt_guard(){
  difference(){
    union(){
      linear_extrude(16)offset(r=5)hull(){for(x=[0,p108e_belt_c])translate([x,0])circle(r=11);}
      for(x=[-22,p108e_belt_c+22],y=[-24,24])translate([x,y,-13])cylinder(d=10,h=13);
    }
    translate([0,0,-1])linear_extrude(14)offset(r=2)hull(){for(x=[0,p108e_belt_c])translate([x,0])circle(r=9);}
    translate([0,0,-2])cylinder(d=28,h=21);
    for(x=[-22,p108e_belt_c+22],y=[-24,24])translate([x,y,-14])cylinder(d=4.6,h=34);
  }
}
module p108e_actuator_local(nut_distance=140,e=0){
  color([.18,.40,.66])translate([0,-e*45,-22])p108e_actuator_carrier();
  translate([0,-e*35,0])p108e_kfl08_model();
  translate([0,-e*25,0])p108e_thrust_stack();
  color([.72,.74,.76])translate([0,-e*15,-30])cylinder(d=8,h=200);
  translate([0,e*5,0]){
    color([.28,.30,.33])translate([0,0,2])p108e_gt2_pulley(8);
    translate([p108e_belt_c,0,2])p108e_gt2_pulley(6);
    translate([0,0,7])p108e_gt2_belt();
  }
  translate([p108e_belt_c,e*25,-12])p108d_fit0186_model();
  translate([0,-e*15,nut_distance])p108e_tr8_nut_model();
  color([.20,.42,.68,.38])translate([0,e*45,1])p108e_belt_guard();
  color([.82,.72,.12])translate([30,35+e*20,24])p108e_switch_model();
}
module p108e_actuator_transform(a){
  n=p108e_mv(a,[0,-180,110]);b=[260,-180,220];u=(n-b)/norm(n-b);q=[-u[2],0,u[0]];
  multmatrix([[q[0],0,u[0],b[0]],[0,-1,0,b[1]],[q[2],0,u[2],b[2]],[0,0,0,1]])children();
}

// Installed review geometry -------------------------------------------------
module p108e_wheel(side=1){
  color([.08,.08,.09])translate([55,side*p108e_wheel_y,0])cylinder(d=200,h=50,center=true);
  color([.82,.48,.12])translate([55,side*p108e_wheel_y,25])p108e_static_wheel_flange();
  color([.22,.55,.82])translate([55,side*p108e_wheel_y,47.8])rotate([180,0,0])p108e_adapter_spider();
  color([.72,.28,.18])translate([55,side*p108e_wheel_y,42.8])p108d_short_dclamp();
  color([.38,.42,.48])translate([55,side*p108e_wheel_y,125])rotate([180,0,0])p108d_d5065_dummy();
}
module p108e_decks(){
  for(side=[-1,1]){
    color([.86,.45,.10])translate([-25,0,52])if(side>0)p108e_deck_half(true,side);else mirror([0,1,0])p108e_deck_half(true,side);
    color([.72,.34,.08])translate([-25,0,-35])if(side>0)p108e_deck_half(false,side);else mirror([0,1,0])p108e_deck_half(false,side);
  }
  // Canonical X length becomes installed Z length; exact contacts -27/+52.
  color([.2,.52,.7])for(x=[-15,155],y=[-210,210])translate([x,y,-27])rotate([0,-90,0])p108e_frame_standoff();
}
module p108e_guide(side=1){
  // Moving V-funnel: 200 mm long, 34.4 degree half-angle.  At -3 degrees
  // its lowest front corner remains about 25.7 mm above the ground plane.
  hull(){
    translate([p108e_guide_throat[0],side*p108e_guide_throat[1],-10])
      cube([p108e_guide_t,p108e_guide_t,p108e_guide_h]);
    translate([p108e_guide_entry[0],side*p108e_guide_entry[1],-10])
      cube([p108e_guide_t,p108e_guide_t,p108e_guide_h]);
  }
}
module p108e_guides(){
  color([.94,.72,.10])for(side=[-1,1])p108e_guide(side);
}
module p108e_ball_sweep(a=angle){
  // Conservative continuous D66 sweep: ground approach -> nip -> P2-105a
  // collection exit [132,0,141].  Only the two A1 wheels may intersect it.
  front=[696,0,33];
  nip=p108e_mv(a,[55,0,0]);
  ski_over=[310,0,110];
  exit=[132,0,141];
  color([.25,.95,.35,.28])union(){
    hull(){translate(front)sphere(d=p108e_ball_d);translate(nip)sphere(d=p108e_ball_d);}
    hull(){translate(nip)sphere(d=p108e_ball_d);translate(ski_over)sphere(d=p108e_ball_d);}
    hull(){translate(ski_over)sphere(d=p108e_ball_d);translate(exit)sphere(d=p108e_ball_d);}
  }
}
module p108e_cheeks(){
  color([.18,.42,.72]){
    translate([0,p108e_cheek_origin_y,0])rotate([90,0,0])p108e_cheek(1);
    translate([0,-p108e_cheek_origin_y,0])rotate([-90,0,0])mirror([0,1,0])p108e_cheek(-1);
  }
}
module p108e_yboss(p,d=24,w=10){translate(p)rotate([90,0,0])cylinder(d=d,h=w,center=true);}
module p108e_fixed_cassette(){
  // Two outboard cassettes: existing arch axes at Y+/-202 route behind the
  // wheel sweep and terminate outside the cheeks.  The common hinge axis is
  // unchanged X/Z and remains coaxial across both sides; no new arch hole.
  color([.15,.36,.65])difference(){
    union(){
      for(s=[-1,1]){
        hull(){p108e_yboss([258,s*202,80],30,10);p108e_yboss([320,s*250,105],28,10);}
        hull(){p108e_yboss([258,s*202,114],30,10);p108e_yboss([320,s*250,105],28,10);}
        hull(){p108e_yboss([320,s*250,105],28,10);p108e_yboss([p108e_pivot[0],s*249,p108e_pivot[2]],34,8);}
      }
    }
    for(s=[-1,1],z=[80,114])p108e_yboss([258,s*202,z],4.6,14);
    p108e_yboss([p108e_pivot[0],-249,p108e_pivot[2]],4.6,12);
    // Positive side carries an annular printed bearing seat; D16 clears the
    // rotating D14 magnet cap while retaining the outboard pivot structure.
    p108e_yboss([p108e_pivot[0],249,p108e_pivot[2]],16,12);
  }
}
module p108e_actuator(a,e=0){n=p108e_mv(a,[0,-180,110]);b=[260,-180,220];p108e_actuator_transform(a)p108e_actuator_local(norm(n-b),e);}
module p108e_encoder(a){
  // Board sits immediately outside the positive cassette face but before the
  // drive-wheel Y envelope (255.5 mm). Magnet face 251.8, chip face 253.3:
  // measured nominal gap = 1.5 mm; shim range remains 0.5..2.5 mm.
  color([.15,.62,.28])for(x=[379,395],z=[43.837,59.837])p108e_yboss([x,253.4,z],5,0.8);
  translate([387,254.6,51.837])rotate([90,0,0])p108e_as5600_board();
  p108e_moving(a)color([.72,.18,.62])translate([0,245.8,0])rotate([-90,0,0])p108e_magnet_cap();
}
module p108e_nut_arm(){
  // Upper-deck contact at Z47; clevis centre is the established moving
  // actuator point [0,-180,110].  It stays above the A1 axial envelope Z25.
  difference(){
    union(){
      hull(){
        translate([-14,-194,60])cube([28,28,4]);
        translate([0,-180,110])sphere(d=32);
      }
      translate([-22,-202,60])cube([44,44,4]);
    }
    translate([0,-180,110])rotate([90,0,0])cylinder(d=12,h=40,center=true);
    for(x=[-13,13],y=[-193,-167])translate([x,y,59])cylinder(d=4.6,h=10);
  }
}
module p108e_stops(){
  // Endpoint faces reuse the P2-108c/P2-108d stop datums; no new arch hole.
  color([.25,.65,.25])for(sa=[-3,20])
    p108e_moving(sa)translate([190,249,0])cube([14,8,38],center=true);
}
module p108e_module(a=angle,e=explode){
  p108e_moving(a){
    p108e_decks();
    p108e_nut_arm();
    p108e_guides();
    translate([0,0,e*20])p108e_cheeks();
    translate([0,0,e*40])p108e_wheel(-1);
    translate([0,0,e*70])p108e_wheel(1);
    color([.75,.25,.75])translate([0,240,88])rotate([90,0,0])cylinder(d=18,h=10,center=true);
  }
  p108e_fixed_cassette();
  p108e_actuator(a,e);
  p108e_stops();
  p108e_encoder(a);
}

if(part=="deck_upper_L")p108e_deck_half(true,-1);
else if(part=="deck_upper_R")p108e_deck_half(true,1);
else if(part=="deck_lower_L")p108e_deck_half(false,-1);
else if(part=="deck_lower_R")p108e_deck_half(false,1);
else if(part=="frame_standoff")p108e_frame_standoff();
else if(part=="guide_L")p108e_guide(-1);
else if(part=="guide_R")p108e_guide(1);
else if(part=="nut_arm")translate([0,0,-43])p108e_nut_arm();
else if(part=="cheek_L")p108e_cheek(-1);
else if(part=="cheek_R")p108e_cheek(1);
else if(part=="d5065_dummy")p108d_d5065_dummy();
else if(part=="static_wheel_flange")p108e_static_wheel_flange();
else if(part=="adapter_spider")p108e_adapter_spider();
else if(part=="short_dclamp")p108d_short_dclamp();
else if(part=="motor_ballast_cage")p108d_motor_ballast_cage();
else if(part=="actuator_carrier")p108e_actuator_carrier();
else if(part=="belt_guard")translate([0,0,16])rotate([180,0,0])p108e_belt_guard();
else if(part=="as5600_mount")p108e_as5600_mount();
else if(part=="magnet_cap")p108e_magnet_cap();
else if(part=="assembly")p108e_module(angle,explode);
else assert(false,str("unknown P2-108e part: ",part));
