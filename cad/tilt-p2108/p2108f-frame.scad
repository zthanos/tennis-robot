// P2-108f Stage 2 — connected static-A1 frame with hard limits and switches.
// No legacy motor adapter, ballast or gas-strut geometry.
use <p2108f-motion.scad>
use <p2108e-real-wheel-bench.scad>

part="assembly";
angle=0;
explode=0;
$fn=48;

wheel_x=55;
wheel_y=129;
wheel_d=200;
wheel_w=50;
guide_t=5;
guide_h=62;
guide_throat=85;          // clear mouth; D68.6 leaves 8.2 mm total
guide_entry=345;          // clear capture width
lower_z=-14;
lower_h=24;
upper_z=52;
upper_h=8;
arc_r0=108;
arc_r1=122;
bridge_x0=95;
bridge_x1=170;
bridge_half_y=60;

function f_beam_angle(a,b)=atan2(b[1]-a[1],b[0]-a[0]);
function f_beam_len(a,b)=sqrt(pow(b[0]-a[0],2)+pow(b[1]-a[1],2));
module f_beam2d(a,b,w=14){hull(){translate(a)circle(d=w);translate(b)circle(d=w);}}

// Fixed-cassette volume expressed in moving coordinates at every operating
// degree. A real 0.4 mm radial manufacturing clearance is part of the cut.
// $fn is pinned: at the file default of 48 the Minkowski fails inside CGAL and
// the relief silently disappears from the exported part.
// clear: radial running clearance to the fixed cassette.
module p108f_cassette_sweep_local(part_z=0,clear=.4,$fn=36){
  // Inverse of p108f_moving(a), then shifted into the part module's own Z.
  // The convex hull of both end poses is a conservative envelope for the
  // monotonic 23-degree rotation; both fixed cassettes are included.
  translate([0,0,-part_z])minkowski(){
    hull()for(a=[-4,21],s=[-1,1])
      rotate([0,a,0])translate([-387,0,-51.837363636])p108f_cassette_stage3c_envelope(s);
    sphere(r=clear,$fn=8);
  }
}
module p108f_cassette_service_relief(part_z=0){
  // Conservative rear/outboard service window also clears the AS5600 board
  // and screw heads; it lies behind the A1 load pad and guide attachments.
  translate([-50,205,-30-part_z])cube([80,30,110]);
}

module p108f_upper_plan_half(){
  difference(){
    union(){
      // Perimeter plus four load paths from the M10 wheel station.
      difference(){
        translate([-25,40])square([195,194]);
        translate([-10,55])square([165,159]);
      }
      for(p=[[-10,55],[155,55],[-10,214],[155,214]])f_beam2d([wheel_x,wheel_y],p,14);
      translate([wheel_x,wheel_y])circle(d=64);
      // Bridge/guide lands and the two deck-to-deck/cheek joint families.
      for(p=[[110,50],[155,50],[105,52],[130,52],[137,210]])
        translate(p)circle(d=18);
    }
    translate([wheel_x,wheel_y])circle(d=12);
    for(p=[[110,50],[155,50],[105,52],[130,52],[137,210]])
      translate(p)circle(d=4.6);
  }
}

module p108f_upper_deck_half(side=1){
  difference(){
    union(){
      difference(){
        linear_extrude(upper_h)p108f_upper_plan_half();
        p108f_cassette_sweep_local(upper_z,side<0?1.0:.4);
      }
      // The actuator-side deck gets four complete washer lands after the
      // cassette relief, so none can be clipped by that service opening.
      if(side<0)for(x=[-13,13],y=[167,193])
        translate([x,y,0])cylinder(d=14,h=upper_h);
      // D14 transverse bosses give the M4 washer a complete annulus despite
      // the nominal 8 mm deck thickness; their faces stop at cheek Y=234.
      for(x=[20,145])translate([x,230,4])rotate([90,0,0])cylinder(d=14,h=8,center=true);
    }
    // Two Y-axis screws clamp the deck edge directly to the cheek face.
    for(x=[20,145])translate([x,235,4])rotate([90,0,0])cylinder(d=4.6,h=20,center=true);
    // The negative-Y deck alone carries the moving G14 arm.
    if(side<0)for(x=[-13,13],y=[167,193])translate([x,y,-1])cylinder(d=4.6,h=upper_h+2);
    if(side<0){
      // Everything ends on the existing Z=60 seating plane, which becomes
      // the one flat print face (only the two boss crowns are trimmed).
      translate([-60,0,upper_h])cube([300,300,20]);
      // The cheek screws otherwise end in a blind hole: a standard M4 nut
      // drops in from the Z=60 face, 4 mm behind the joint, and the hole runs
      // 1.5 mm deeper so that an M4x20 tip cannot bottom out.
      for(x=[20,145])translate([x,0,4]){
        translate([0,230,0])rotate([90,0,0])cylinder(d=8.4,h=3.6,$fn=6);
        translate([-3.65,226.4,0])cube([7.3,3.6,20]);
        translate([0,226,0])rotate([90,0,0])cylinder(d=4.6,h=2.5);
      }
    }
  }
}

module p108f_upper_deck_L_print(){
  // Installed (mirrored) hand, turned over so the Z=60 face lies on the bed.
  translate([0,0,upper_h])rotate([180,0,0])mirror([0,1,0])p108f_upper_deck_half(-1);
}
module p108f_cheek_L_print(){
  // Installed (mirrored) hand with the inner |Y|234 joint face on the bed.
  translate([0,0,10])rotate([180,0,0])mirror([0,1,0])p108f_cheek(-1);
}

module p108f_cheek_deck_screw(x=20){
  // Moving frame, installed Y-: M4x20, washer 0.8, head outside; nut in slot.
  translate([x,0,upper_z+4]){
    translate([0,-224.8,0])rotate([90,0,0])cylinder(d=4,h=20);
    translate([0,-244,0])rotate([90,0,0])cylinder(d=9,h=.8);
    translate([0,-244.8,0])rotate([90,0,0])cylinder(d=7,h=4);
    translate([0,-226.7,0])rotate([90,0,0])cylinder(d=8.08,h=3.2,$fn=6);
  }
}

// Guide/pocket screws sit on the arc centreline (R115 about the wheel axis):
// 4.7 mm of material each side of the D4.6 hole and 8 mm to the D200 wheel.
// The earlier (155,84) lay on R109.7, where both limits cannot hold at once.
function p108f_pocket_screw(i)=[wheel_x+115*cos([-19,-11.5][i]),wheel_y+115*sin([-19,-11.5][i])];

module p108f_lower_pocket_half(){
  c=1.5; // softened top and bottom edges
  $fn=180;
  r0=arc_r0/cos(180/$fn); // facet midpoints stay on R108
  difference(){
    union(){
      intersection(){
        translate([wheel_x,wheel_y,0])rotate_extrude()
          polygon([[r0+c,0],[arc_r1-c,0],[arc_r1,c],[arc_r1,lower_h-c],
                   [arc_r1-c,lower_h],[r0+c,lower_h],[r0,lower_h-c],[r0,c]]);
        // Radial cut through the first screw, square cheek seat at Y=234; the
        // X=84.9 edge removes the feather of the inner arc against the cheek.
        translate([0,0,-1])linear_extrude(lower_h+2)
          polygon([[wheel_x,wheel_y],[wheel_x+200*cos(-19),wheel_y+200*sin(-19)],
                   [260,234],[84.9,234],[84.9,wheel_y]]);
      }
      // Round ball-side end, tangent to both arc faces.
      translate(p108f_pocket_screw(0))rotate_extrude()
        polygon([[0,0],[7-c,0],[7,c],[7,lower_h-c],[7-c,lower_h],[0,lower_h]]);
    }
    for(i=[0,1])translate(p108f_pocket_screw(i))translate([0,0,-1])cylinder(d=4.6,h=lower_h+2);
    p108f_cassette_sweep_local(lower_z);
    // Cheek screws M4x16 (X90) and M4x20 (X110): AF7.3 nut recesses open to
    // the wheel side, seats 1.6 and 5 mm behind the cheek joint.
    for(q=[[90,232.4],[110,229]])translate([q[0],q[1],12]){
      rotate([90,0,0])rotate(30)cylinder(d=7.3/cos(30),h=14,$fn=6);
      translate([0,7,0])rotate([90,0,0])cylinder(d=4.6,h=20,center=true);
    }
  }
}

module p108f_upper_bridge(){
  difference(){
    translate([bridge_x0,-bridge_half_y,0])cube([bridge_x1-bridge_x0,2*bridge_half_y,6]);
    for(x=[110,155],y=[-50,50])translate([x,y,-1])cylinder(d=4.6,h=8);
  }
}

module p108f_frame_standoff(){difference(){cylinder(d=14,h=42);translate([0,0,-1])cylinder(d=4.6,h=44);}}
module p108f_limit_tongue_plan(){
  // The D17 end pad leaves 2.55 mm around the 11.9 mm nut pocket.  Its small
  // radial crown is the only portion outside R55; the rest stays inside the
  // Stage-2 envelope and the inner pad keeps this a single print.
  hull(){
    translate([18*cos(152.5),18*sin(152.5)])circle(d=18);
    translate([48*cos(152.5),48*sin(152.5)])circle(d=17);
  }
}
module p108f_limit_tongue_feature(){linear_extrude(10)p108f_limit_tongue_plan();}

module p108f_cheek(side=1){
  // Canonical XY becomes installed XZ. The lower edge follows the -3 degree
  // 15 mm ground plane; direct Y-axis screws clamp its face to both decks.
  difference(){
    union(){
      linear_extrude(10)union(){
        difference(){
          polygon([[-25,-30],[-25,105],[0,118],[170,58],[170,-27]]);
          polygon([[12,-18],[18,26],[142,44],[150,-10],[90,-20]]);
        }
        // Full M4 washer lands and load ribs for the two lower joints.
        for(x=[90,110])hull(){translate([x,-2])circle(d=14);translate([x,-24])circle(d=14);}
      }
      // One short rear tongue per cheek carries the M6 moving limit pin.
      p108f_limit_tongue_feature();
    }
    translate([0,0,-1])cylinder(d=8.4,h=12); // M8 main pivot, clamped to cheek
    // D16.4 x5 counterbore receives the ISO 7089 washer and part of the
    // DIN 985 nut while preserving 5 mm of cheek below the washer.
    translate([0,0,-.1])cylinder(d=16.4,h=5.1);
    // Direct Y-axis cheek/deck joints; no inward flange enters the A1 or the
    // fixed cassette envelope.
    for(x=[90,110])translate([x,-2,-1])cylinder(d=4.6,h=12);
    for(x=[20,145])translate([x,56,-1])cylinder(d=4.6,h=12);
    translate([48*cos(152.5),48*sin(152.5),-1])cylinder(d=6.4,h=12);
    // M6 standard nut enters from the installed inner face and remains fully
    // inside the 10 mm tongue (|Y|234..239.2).  The 4.8 mm outer skin retains
    // it while the bolt head and washer stay on the outside.  D11.9 = AF10.3,
    // so an AF10 nut can really be pushed into a printed pocket.
    translate([48*cos(152.5),48*sin(152.5),4.8])cylinder(d=11.9,h=6,$fn=6);
  }
}

module p108f_guide(side=1){
  tc=guide_throat/2+guide_t/2;
  ec=guide_entry/2+guide_t/2;
  // Captive M4 nyloc below the flange: no spanner fits beside the wall.
  for(x=[110,155])translate([x,side*50,43])difference(){
    cylinder(d=14,h=5.01);
    translate([0,0,-1])cylinder(d=7.3/cos(30),h=6,$fn=6);
    cylinder(d=4.6,h=6);
  }
  difference(){
    union(){
      hull(){
        translate([115,side*tc,21])cube([guide_t,guide_t,guide_h],center=true);
        translate([309,side*ec,21])cube([guide_t,guide_t,guide_h],center=true);
      }
      // Upper flange seats on the upper-deck underside and shares the two
      // M4 holes of the upper bridge, (110,50) and (155,50).
      translate([0,0,48])linear_extrude(4)hull(){
        for(p=[[110,50],[155,50]])translate([p[0],side*p[1]])circle(d=16);
        translate([150,side*68.5])circle(d=5);
      }
      // One lower tab seats on the pocket and grows out of the guide wall.
      translate([0,0,10])linear_extrude(5)difference(){
        hull(){
          for(i=[0,1])translate([p108f_pocket_screw(i)[0],side*p108f_pocket_screw(i)[1]])circle(d=14);
          for(p=[[153,70.46],[180,88.56]])translate([p[0],side*p[1]])circle(d=5);
        }
        translate([wheel_x,side*wheel_y])circle(r=arc_r0,$fn=180);
      }
    }
    for(x=[110,155])translate([x,side*50,47])cylinder(d=4.6,h=7);
    for(i=[0,1])translate([p108f_pocket_screw(i)[0],side*p108f_pocket_screw(i)[1],9])cylinder(d=4.6,h=7);
    // 3 mm running clearance to the D200 wheel at the throat; the same cut
    // keeps the wall out of the nut pocket below (110,50).
    translate([wheel_x,side*wheel_y,-11])cylinder(r=wheel_d/2+3.05,h=59,$fn=180);
  }
}

module p108f_static_wheel(side=1){
  color([.06,.06,.07])translate([wheel_x,side*wheel_y,0])cylinder(d=wheel_d,h=wheel_w,center=true);
  // Purchased 6200 bearing: 10x30x9, represented at the wheel mid-plane.
  color([.52,.54,.56])translate([wheel_x,side*wheel_y,0])difference(){cylinder(d=30,h=9,center=true);cylinder(d=10,h=11,center=true);}
  // One M10x80 through deck D12, 47.5 mm spacer and bearing. Head is above
  // deck; washer+nyloc remain below the bearing. No P2-40 flange is used.
  color([.72,.74,.76])translate([wheel_x,side*wheel_y,-14])cylinder(d=10,h=80);
  color([.45,.47,.50])translate([wheel_x,side*wheel_y,4.5])difference(){cylinder(d=16,h=47.5);cylinder(d=10.4,h=49);}
  color([.60,.62,.65])translate([wheel_x,side*wheel_y,60])cylinder(d=18,h=4);
  color([.60,.62,.65])translate([wheel_x,side*wheel_y,-14])cylinder(d=17,h=8);
}

module p108f_frame(a=angle,e=explode){
  p108f_moving(a){
    for(s=[-1,1]){
      color([.86,.45,.10])translate([0,0,upper_z])
        if(s>0)p108f_upper_deck_half(s);else mirror([0,1,0])p108f_upper_deck_half(s);
      color([.72,.34,.08])translate([0,0,lower_z])
        if(s>0)p108f_lower_pocket_half();else mirror([0,1,0])p108f_lower_pocket_half();
      color([.94,.72,.10])p108f_guide(s);
      color([.08,.38,.72])translate([0,s*244,0])rotate([s*90,0,0])
        if(s>0)p108f_cheek(s);else mirror([0,1,0])p108f_cheek(s);
      translate([0,0,e*30])p108f_static_wheel(s);
    }
    color([.80,.55,.12])translate([0,0,60])p108f_upper_bridge();
  }
}

module p108f_stage1_assembly(a=angle,e=explode){p108f_motion_assembly(a);p108f_frame(a,e);}

if(part=="upper_deck_L")p108f_upper_deck_L_print();
else if(part=="upper_deck_R")p108f_upper_deck_half(1);
else if(part=="lower_pocket_L")mirror([0,1,0])p108f_lower_pocket_half();
else if(part=="lower_pocket_R")p108f_lower_pocket_half();
else if(part=="upper_bridge")p108f_upper_bridge();
else if(part=="frame_standoff")p108f_frame_standoff();
else if(part=="guide_L")translate([0,0,10])p108f_guide(-1);
else if(part=="guide_R")translate([0,0,10])p108f_guide(1);
else if(part=="cheek_L")p108f_cheek_L_print();
else if(part=="cheek_R")translate([0,0,38])p108f_cheek(1);
else if(part=="assembly")p108f_stage1_assembly(angle,explode);
else assert(false,str("unknown P2-108f frame part: ",part));
