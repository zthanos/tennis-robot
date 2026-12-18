// Review-only exact meshes for the P2-108d wheel-to-printed-context check.
use <../modular-test-chassis/modular-chassis-v3.scad>
use <../modular-test-chassis/shared-flywheel-p273-bolted-ski.scad>
use <p2108d-real-wheel-bench.scad>
context="chassis";
check_angle=-3;
$fn=96;
if(context=="chassis")frame_assembly();
else if(context=="ski")p273_ski_mount_assembly();
else if(context=="wheels")p108d_moving(check_angle)for(side=[-1,1])translate([55,side*129,0])cylinder(d=200,h=50,center=true);
else assert(false,str("unknown clearance context: ",context));
