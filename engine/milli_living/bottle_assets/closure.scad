// Separate two-ended contact gauge, never included in an episode.
// Requires BOSL2 at the revision in README.md.
// Both ends are PCO1881. The underside cap is already installed.
// Its outer face is at Z = 0. The right-hand cap rests on its skirt.
include <BOSL2/std.scad>
include <BOSL2/bottlecaps.scad>

$fn = 128;
wall = 2;
neck = 17 + 5;
bridge = 5;
height = 2*neck + bridge;
translate([0,0,wall+height/2])
    bottle_adapter(neck1="pco1881", neck2="pco1881", transition=bridge);
color("MidnightBlue") rotate([180,0,0])
    bottle_cap("pco1881", wall=wall, anchor=TOP);
color("RoyalBlue") translate([70,0,0]) bottle_cap("pco1881", wall=wall, anchor=BOTTOM);
