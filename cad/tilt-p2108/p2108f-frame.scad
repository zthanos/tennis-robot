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
module p108f_cassette_sweep_local(part_z=0){
  // Inverse of p108f_moving(a), then shifted into the part module's own Z.
  // The convex hull of both end poses is a conservative envelope for the
  // monotonic 23-degree rotation; both fixed cassettes are included.
  translate([0,0,-part_z])minkowski(){
    hull()for(a=[-4,21],s=[-1,1])
      rotate([0,a,0])translate([-387,0,-51.837363636])p108f_fixed_cassette(s,false);
    sphere(r=.4,$fn=8);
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
        p108f_cassette_sweep_local(upper_z);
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
  }
}

module p108f_arc_plan_half(){
  intersection(){
    difference(){
      translate([wheel_x,wheel_y])circle(r=arc_r1);
      translate([wheel_x,wheel_y])circle(r=arc_r0);
    }
    // Cut behind the straight guide. Nothing remains below the wheel or in
    // the funnel. Rear tangent is retained as one continuous pocket member.
    polygon([[75,66],[140,66],[195,105],[195,234],[75,234]]);
  }
}

module p108f_lower_pocket_half(){
  difference(){
    union(){
      linear_extrude(lower_h)p108f_arc_plan_half();
      for(p=[[155,84],[162,90]])
        linear_extrude(lower_h)translate(p)circle(d=12);
    }
    for(p=[[155,84],[162,90]])
      translate([p[0],p[1],-1])cylinder(d=4.6,h=lower_h+2);
    p108f_cassette_sweep_local(lower_z);
    for(x=[90,110])translate([x,235,12])rotate([90,0,0])cylinder(d=4.6,h=20,center=true);
  }
}

module p108f_upper_bridge(){
  difference(){
    translate([bridge_x0,-bridge_half_y,0])cube([bridge_x1-bridge_x0,2*bridge_half_y,6]);
    for(x=[110,155],y=[-50,50])translate([x,y,-1])cylinder(d=4.6,h=8);
  }
}

module p108f_frame_standoff(){difference(){cylinder(d=14,h=42);translate([0,0,-1])cylinder(d=4.6,h=44);}}
module p108f_stop_striker_plan(){translate([16,-2])square([24,4]);}
module p108f_stop_connector_plan(){
  union(){
    // The connector remains inside the cheek thickness; only the R16...40
    // contact pad protrudes inward toward the fixed hard stop.
    translate([38,-2])square([175,4]);
    translate([60,-2])square([4,42]);
  }
}
module p108f_switch_cam_plan(){translate([199,-2])square([12,4]);}
module p108f_stop_striker_feature(){
  union(){
    translate([0,0,9])linear_extrude(3)p108f_stop_striker_plan();
    linear_extrude(10)p108f_stop_connector_plan();
  }
}
module p108f_switch_cam_feature(){translate([0,0,9])linear_extrude(18)p108f_switch_cam_plan();}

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
      // The stop tongue overlaps each fixed block by 2 mm axially. The
      // switch cam reaches the fixed roller but remains clear of its body.
      p108f_stop_striker_feature();
      p108f_switch_cam_feature();
    }
    translate([0,0,-1])cylinder(d=8.4,h=12); // M8 main pivot, clamped to cheek
    // D16.4 x5 counterbore receives the ISO 7089 washer and part of the
    // DIN 985 nut while preserving 5 mm of cheek below the washer.
    translate([0,0,-.1])cylinder(d=16.4,h=5.1);
    // Direct Y-axis cheek/deck joints; no inward flange enters the A1 or the
    // fixed cassette envelope.
    for(x=[90,110])translate([x,-2,-1])cylinder(d=4.6,h=12);
    for(x=[20,145])translate([x,56,-1])cylinder(d=4.6,h=12);
  }
}

module p108f_guide(side=1){
  tc=guide_throat/2+guide_t/2;
  ec=guide_entry/2+guide_t/2;
  difference(){
    union(){
      hull(){
        translate([115,side*tc,21])cube([guide_t,guide_t,guide_h],center=true);
        translate([309,side*ec,21])cube([guide_t,guide_t,guide_h],center=true);
      }
      // Upper flange seats on the upper-deck underside.
      translate([95,side>0?42.5:-67.5,48])cube([45,25,4]);
      // Two lower tabs seat on top of the pocket arc, behind the guide line.
      for(p=[[155,84],[162,90]])hull(){
        translate([p[0],side*p[1],10])cylinder(d=12,h=5);
        translate([p[0]-10,side*(p[1]-10),10])cylinder(d=8,h=5);
      }
    }
    for(x=[105,130])translate([x,side*52,47])cylinder(d=4.6,h=7);
    for(p=[[155,84],[162,90]])translate([p[0],side*p[1],9])cylinder(d=4.6,h=7);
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

if(part=="upper_deck_L")p108f_upper_deck_half(-1);
else if(part=="upper_deck_R")p108f_upper_deck_half(1);
else if(part=="lower_pocket_L")p108f_lower_pocket_half();
else if(part=="lower_pocket_R")p108f_lower_pocket_half();
else if(part=="upper_bridge")p108f_upper_bridge();
else if(part=="frame_standoff")p108f_frame_standoff();
else if(part=="guide_L")translate([0,0,10])p108f_guide(-1);
else if(part=="guide_R")translate([0,0,10])p108f_guide(1);
else if(part=="cheek_L")translate([0,0,38])p108f_cheek(-1);
else if(part=="cheek_R")translate([0,0,38])p108f_cheek(1);
else if(part=="assembly")p108f_stage1_assembly(angle,explode);
else assert(false,str("unknown P2-108f frame part: ",part));
