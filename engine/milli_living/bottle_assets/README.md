# Empty 500 mL PET bottle and PCO 1881 closure

The neck and mating cap follow the [BOSL2 reference designs](https://github.com/BelfrySCAD/BOSL2/blob/653e1b875ccce51804d5f911e0c3abec1ad19fc5/bottlecaps.scad).
The nominal 28 mm [PCO 1881 beverage finish](https://www.amcor.com/product-listing/28mm-flat-cap-pco-1881-40-vol)
is widely used. Its drawing reference is ISBT 3784253-21. The matching
closure in BOSL2 is the library authors' design. No commercial cap
interior, sealing performance or measured holding torque is claimed.

## Source and configuration

- [Raw source](https://raw.githubusercontent.com/BelfrySCAD/BOSL2/653e1b875ccce51804d5f911e0c3abec1ad19fc5/bottlecaps.scad), SHA-256 `1d0b6674c81d9d0c93332c97f1cc66a59cdefc8ce44c9a2343eaa88ed729718c`.
- [BSD 2-Clause license](LICENSE), source SHA-256 `6f6c2df70f76eb06bd9ce2de160fd03bee5c6d777989120d50e572e7c412052c`.
- [Innerscene PET bottle, CC0](https://www.innerscene.com/tools/library/3d-parts/pet-beverage-bottle-500-ml-with-screw-cap-bc40e476).
  [Download the original GLB](https://www.innerscene.com/api/library/pet-beverage-bottle-500-ml-with-screw-cap-bc40e476/download),
  SHA-256 `99fb4f298811913091db98695caf9326ae1887a475f54ec2bf6726ba35fa2552`.
  The reused outer and inner wall geometry in `shell.npz` is CC0. The 7,800 triangles
  span 65 × 65 × 178 mm. The five lowest vertices are 17.875 mm from the axis.
  The source shoulder tapers from radius 32.5 at height 128 to 12.5 at 178 mm.
  The label wraps between 52.5 and 109.5 mm at radius 32.15. Artwork is new.
  The smooth neck above 178 mm and the closed cap are replaced by the functional
  BOSL2 assembly. This puts the open mouth at 203 mm instead of the source mesh's
  202 mm, giving the same nominal 205 mm height when closed. This is a hybrid
  assembly. The 500 mL designation is nominal. The empty mass estimate is 22 g.
  Reproduce `shell.npz` and the handset keypad together with
  [prepare_household.py](../../../tools/prepare_household.py) and the
  [handset source](../remote_assets/SOURCE.md).
- [ALPLA KR-500-1881 dimensional drawing](https://product-catalogue.alpla.com/sites/default/files/2020-12/kr-500-1881.pdf#page=1)
  independently gives Ø65 mm and a 20 g preform for a different 228 mm bottle.
  Its footprint is not used in this model.
- `closure.scad` is the separate open-source mating gauge with two necks.
  It is not loaded into the scene. The episode contains one full-height
  upright bottle (`bottle.py`, `pet_art.py`) and a loose cap.
- See `_bc_pco_dimensions`, `_bc_pet_specs`, `_bc_standard_cap_profile`,
  `_bc_cap_entry_radius`, and `_bc_resolve_cap`. The finish has a
  24.2 mm root diameter, 27.4 mm crest diameter, 2.70 mm single-start
  lead, 650° sweep and four vent directions. The cap uses a nominal
  0.10 mm radial design offset and 2 mm walls.

## Simulation scope

In revision `pet500-pco1881-v3` the five partial foot patches are centred at the
five measured contact vertices. Cylinders of radius 4.86 mm approximate their
bearing surfaces, and stacked cylinders approximate the curved shoulder and
two grooves. Reset sampling also keeps the upper bottle clear of the union
of the original six robots' home locations and inside their head cameras' fields of view.

The petaloid bottom, body and neck form one free, unballasted assembly. The
blue closure has its own free joint. Gravity and table friction support
both objects. No weld, guide, driven screw axis or magnetic alignment
acts on either part. Thread facets are inclined with the actual lead.
Their rectangular 1.32 and 0.94 mm working sections, 15° end tapers,
9.40 mm skirt, closed interior below the open neck and stepped bead are coarse
simulation approximations. The moving surfaces do not resolve molded
radii, leakage, elastic seal compression, or tamper bands. Rigid-body
inertias, friction, tracking thresholds and release dwell are provisional
and need validation against physical measurements.

Run `bash milli python tools/check_bottle.py` to sample the mating path and
exercise gravity settling, interference and observer rejection. Prescribed
poses belong only to the offline gauge. This test is independent of robot
policy performance.

The dynamic check starts from an aligned free cap with its ceiling
8.5 mm above the mouth. It uses a 0.05 N axial force, a bounded
0.55 mN·m torque with a velocity target and no lateral support. It checks
the slope of axial feed against measured relative rotation, unloads,
pulls with 0.065 N for 250 ms and unloads again. The loading schedule is
a numerical regression, not a claim of representative user-applied
forces. The cap receives no prescribed trajectory. The same initial
condition with axial load only and with reverse torque should both
leave a gap. This is deliberately a contact test at one initial phase.
The episode success flag must remain false on all three paths because
no robot gripped or lifted the lid.
