// P2-40 wheel flange locked after physical P2-106d PASS (2026-12-22).
// Geometry datum only: operation still requires the specified final material,
// balance/runout verification and guarded overspeed test.
$fn=96;
part="wheel_flange";

p240_flange_hub_socket_d=40.4;
p240_flange_hub_socket_depth=12.8;
p240_flange_face_t=5.0;
p240_flange_d=82;
p240_flange_sleeve_od=49;
p240_flange_wheel_pcd=62.4;
p240_flange_wheel_hole_d=6.8;
p240_flange_spider_pcd=70;
p240_flange_spider_hole_d=4.6;

assert(p240_flange_hub_socket_d==40.4);
assert(p240_flange_wheel_pcd==62.4);
assert(p240_flange_wheel_hole_d==6.8);

module p240_final_wheel_flange(){
  difference(){
    union(){
      cylinder(d=p240_flange_d,h=p240_flange_face_t);
      translate([0,0,p240_flange_face_t])
        cylinder(d=p240_flange_sleeve_od,h=p240_flange_hub_socket_depth);
    }
    translate([0,0,-1])
      cylinder(d=p240_flange_hub_socket_d,
               h=p240_flange_face_t+p240_flange_hub_socket_depth+2);
    for(a=[0:90:270])
      translate([p240_flange_wheel_pcd/2*cos(a),
                 p240_flange_wheel_pcd/2*sin(a),-1])
        cylinder(d=p240_flange_wheel_hole_d,h=p240_flange_face_t+2,$fn=48);
    for(a=[45:90:315])
      translate([p240_flange_spider_pcd/2*cos(a),
                 p240_flange_spider_pcd/2*sin(a),-1])
        cylinder(d=p240_flange_spider_hole_d,h=p240_flange_face_t+2,$fn=40);
  }
}

if(part=="wheel_flange")p240_final_wheel_flange();
else assert(false,str("unknown P2-40 final wheel-flange part: ",part));
