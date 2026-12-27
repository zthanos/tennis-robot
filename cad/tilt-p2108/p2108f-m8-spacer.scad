// Printed M8 spacer between the 608ZZ inner ring and the cheek: Ø13 x Ø8.3 x 3.
// Same size as p108f_m8_spacer in p2108f-motion.scad. Prints flat, no supports.
$fn=96;
difference(){cylinder(d=13,h=3);translate([0,0,-1])cylinder(d=8.3,h=5);}
