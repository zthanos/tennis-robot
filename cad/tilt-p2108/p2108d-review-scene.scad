// P2-108d review-only composition. Manufacturing datums live in
// p2108d-real-wheel-bench.scad; this file adds the current printed context.
use <../modular-test-chassis/modular-chassis-v3.scad>
use <../modular-test-chassis/shared-flywheel-p273-bolted-ski.scad>
use <../arch-tilt-p293/p293-arch-tilt-release.scad>
use <../arch-tilt-p293/p299g-sensor-beam.scad>
use <p2108d-real-wheel-bench.scad>

angle=0;
explode=0;
show_keepouts=false;
$fn=48;

module p108d_current_arch(){
  color([.12,.34,.62]) union(){
    // Remove only the obsolete split beam/sleeve from the active release
    // assembly. The mast ends at Y+/-150 remain untouched.
    difference(){
      arch_release_assembly();
      translate([390,0,354])cube([36,280,32],center=true);
    }
    p299g_sensor_beam();
  }
}

module p108d_drive_wheels(){
  // User-measured active envelopes: D170 x 83 at X-65/300, Y+/-297, Z85.
  color([.055,.06,.065])for(x=[-65,300],y=[-297,297])
    translate([x,y,85])rotate([90,0,0])cylinder(d=170,h=83,center=true);
}

module p108d_basket_keepout(){
  // P2-105a design envelope, shown only for review; not a datum import.
  color([.15,.75,.30,.15])hull(){
    translate([-120,0,(126+375)/2])cube([1,344,375-126],center=true);
    translate([225,0,(99.5+250)/2])cube([1,250,250-99.5],center=true);
  }
}

module p108d_legend(){
  // Numeric keys remain readable in close-up renders and correspond to the
  // assembly list printed into the PNG by annotate-p2108d-renders.py.
  keys=[
    ["1",[.18,.42,.72],[390,-255,245]],
    ["2",[.86,.45,.10],[430,-255,245]],
    ["3",[.05,.05,.06],[470,-255,245]],
    ["4",[.38,.42,.48],[510,-255,245]],
    ["5",[.82,.48,.12],[550,-255,245]],
    ["6",[.75,.25,.75],[590,-255,245]]];
  for(k=keys)color(k[1])translate(k[2])rotate([90,0,0])linear_extrude(1)
    text(k[0],size=18,halign="center",valign="center");
}

color([.26,.28,.31])frame_assembly();
p108d_drive_wheels();
color([.08,.56,.78])p273_ski_mount_assembly();
p108d_current_arch();
if(show_keepouts)p108d_basket_keepout();
p108d_module(angle,explode);
// Text labels are added after rendering so Greek and long component names
// remain legible without obscuring the mechanism.
