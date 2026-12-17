# Freestanding tapered planter

The balcony scene uses Barrett Clark's [printed-planter-scad](https://github.com/barrettclark/printed-planter-scad/tree/45aa26380e095524f174b2ed5b6096b494a39003).
The [customizer](https://github.com/barrettclark/printed-planter-scad/blob/45aa26380e095524f174b2ed5b6096b494a39003/planter.scad)
sets the outer cone. [insert.scad](https://github.com/barrettclark/printed-planter-scad/blob/45aa26380e095524f174b2ed5b6096b494a39003/modules/insert.scad)
defines the cavity, support ledge, seat and rim transition.
[decoration.scad](https://github.com/barrettclark/printed-planter-scad/blob/45aa26380e095524f174b2ed5b6096b494a39003/modules/decoration.scad)
defines the etched vertical ribs. The original work is MIT licensed.

## Recreate the nominal CAD profile

In the checked-out source, use these OpenSCAD Customizer settings. Diameters, heights and depths are millimetres.

```openscad
outer_mode = "custom";
outer_top_d = 150;
outer_bottom_d = 110;
outer_height = 120;
insert_preset = "custom";
insert_top_d = 130;
insert_bottom_d = 90;
insert_height = 112;
body_clearance = 3;
fit_clearance = 0.3;
bottom_margin = 5;
floor_thickness = 3;
wall_thickness = 3;
ledge_engagement_height = 8;
ledge_ramp_height = 2;
pattern_type = "ridges";
pattern_orientation = "vertical";
relief_mode = "etched";
pattern_depth = 1.2;
pattern_repeat = 64;
drainage_holes_enabled = false;
```

The customizer's *insert* dimensions define the cavity. The interior radius increases
from 48 mm at 8 mm height to 68 mm at 112 mm, narrowing over 2 mm to 65.3 mm.
The final 6 mm form the interior seat. MILLI uses the shell directly filled
with soil to a nominal 105 mm. No separate nursery insert or tray is present.

## Simulation choices

The shell and root ball share a single unanchored free body. It starts 0.025 mm
above the floor to settle under gravity. The sloping wall uses 36 inclined
contact facets. The upper lip remains open and the soil top is a collision
surface. The two wall rings above it approximate the ledge. A surface finish
uses tapered grooves, a rounded lip, turning marks, fired-clay coloration,
soil relief, bark, crumbs and pumice. These details follow the same body
without separate collision shapes.

The density estimates of 1.78 g/cm³ for the fired-clay appearance variant
and 0.62 g/cm³ for the soil are assumptions. A 0.25 mm slice integration
of the smooth profile gives approximately 1.273 kg and a centre of mass
58.69 mm above the base before adding stems and leaves. The density,
friction, clay appearance and particular dimensions are simulation choices.
No weighing or retail product identification is claimed.

## Source file SHA-256 at revision 45aa26380e095524f174b2ed5b6096b494a39003

```text
533dc1f3929b1a0c37632cd8600192aab0cf3b9639001bb0931fe72629cdf96b  planter.scad
6709271ba2114a3be98fd7c909a1363df4a83fd048610509db77367ffdb90030  modules/insert.scad
de8f45795330f82563cf781ecf99a3f8e133c2e9085f4e56c7a5545b16792437  modules/decoration.scad
541a7ecf9c94fc92ba1dbe690c629e51005eab56ef34ddf0568863b39bd785c1  LICENSE
```

## Original notice

```text
MIT License

Copyright (c) 2026 Barrett Clark

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```
