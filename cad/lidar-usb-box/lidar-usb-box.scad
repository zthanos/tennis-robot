// Snap-together case for the RPLIDAR C1 USB adapter board.
// Measured by the user 2026-12-23: 45 x 22 x 12 mm (board with components).
// Print: both parts exactly as exported, PETG, 0.2 mm layers, no supports.
part="assembly"; // base | lid | assembly | section
board=[45,22,12];
clr=0.4;          // clearance per side around the board
wall=2.4; floor_t=1.6; r_out=3;
cable_d=6;        // round lidar-cable opening
usb=[13,8];       // opening for the USB-C plug body, width x height
lap=3.4;          // overlap of the two halves
gap=0.2;          // sliding gap per side in the overlap
tongue_t=1.2; bump=0.45;
$fn=48;

in=[board[0]+2*clr,board[1]+2*clr,board[2]+2*clr];
out=[in[0]+2*wall,in[1]+2*wall,in[2]+2*floor_t];
zc=out[2]/2;      // both openings are centred on the board height
z0=zc-lap/2;      // outside seam

module rbox(s,r,h){linear_extrude(h)offset(r)square([s[0]-2*r,s[1]-2*r],center=true);}
module openings(){
  translate([-out[0]/2,0,zc])rotate([0,90,0])cylinder(d=cable_d,h=3*wall,center=true);
  translate([out[0]/2,0,zc])rotate([0,90,0])linear_extrude(3*wall,center=true)
    offset(2)square([usb[1]-4,usb[0]-4],center=true);
}
// Openings are carried to each rim so that the cable is laid in, not threaded.
module base_cut(){hull(){openings_side(-1);translate([0,0,lap])openings_side(-1);}hull(){openings_side(1);translate([0,0,lap])openings_side(1);}}
module lid_cut(){hull(){openings_side(-1);translate([0,0,-lap])openings_side(-1);}hull(){openings_side(1);translate([0,0,-lap])openings_side(1);}}
module openings_side(s){intersection(){openings();translate([s*50,0,0])cube([100,100,100],center=true);}}
module ridge(grow=0){
  // snap ridges along the two long sides
  for(s=[-1,1])translate([0,s*(in[1]/2+tongue_t),zc+.3])rotate([0,90,0])
    cylinder(r=bump+grow,h=28+4*grow,center=true,$fn=4);
}
module base(){
  difference(){
    union(){
      rbox(out,r_out,z0);
      rbox([in[0]+2*tongue_t,in[1]+2*tongue_t],r_out-wall+tongue_t,z0+lap);
      ridge();
    }
    translate([0,0,floor_t])rbox(in,.6,out[2]);
    base_cut();
  }
}
module lid(){
  difference(){
    translate([0,0,z0])rbox(out,r_out,out[2]-z0);
    translate([0,0,-1])rbox(in,.6,out[2]-floor_t+1);
    translate([0,0,-1])rbox([in[0]+2*tongue_t+2*gap,in[1]+2*tongue_t+2*gap],r_out-wall+tongue_t+gap,z0+lap+gap+1);
    ridge(.1);
    lid_cut();
    // fingernail / screwdriver slots to open it again
    for(s=[-1,1])translate([s*18,-out[1]/2,z0])cube([8,1.6,1.6],center=true);
  }
}
module board_ref(){translate([0,0,zc])cube(board,center=true);}
if(part=="base")base();
if(part=="lid")translate([0,0,out[2]])rotate([180,0,0])lid();
if(part=="assembly"){color("SteelBlue")base();color("Orange")translate([0,0,14])lid();color("Green")translate([0,0,0])board_ref();}
if(part=="section")difference(){union(){color("SteelBlue")base();color("Orange")lid();}translate([0,-50,-1])cube(200);}
if(part=="closed"){color("SteelBlue")base();color("Orange")lid();}
if(part=="hit")intersection(){base();lid();}
if(part=="hit_board")intersection(){board_ref();union(){base();lid();}}
if(part=="hit_slide")intersection(){base();translate([0,0,1.2])lid();}
echo(out=out,z0=z0);
