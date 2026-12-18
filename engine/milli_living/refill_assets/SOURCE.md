# Straight-in ballpoint refill and full exchange

`life/change-refill` starts with an empty cartridge installed. A second,
ink-filled cartridge lies loose on the desk. `life/refill` isolates the
insertion phase, starting from a bare barrel. The pen has a fixed tip.
The geometry omits a clicker, a threaded nose, a spring and a writing test.

## Open geometry

* Cameron187, [Customizable Triangular Pen](https://www.thingiverse.com/thing:1460520),
  2016-04-02, Creative Commons Attribution (CC BY), source file
  `CustomizableTriangularPen.scad`. The creator describes the part as a
  printable body for a BIC ink stick. This implementation uses the drawing's
  unlettered geometry, the explicit nominal cartridge dimensions before
  printer tolerance, and the original taper. The two-stage bore is approximated
  by an 18-sided tangent polygon. Each wall sector is convex. The very last
  0.16 mm of taper is cut off to avoid a zero-thickness lip.
* Original source text and license were inspected in the
  [public Thingiverse OpenSCAD archive](https://huggingface.co/datasets/redcathode/thingiverse-openscad),
  row `thingiverse_id=1460520`. SHA-256 of the original UTF-8 `scad` field
  including delimiters and line endings is
  `67ccb88ff3d6a9ab936c0716c6e0b66730054293c2e05d6210945ffb37c43fee`.
  The source snapshot `data/train-00000-of-00001.parquet` hashes to
  `5815a78f668abcb8ec1373e2bd49a468521ef732eee8e53104132f71373f8ef7`.
  Use `python engine/milli_living/refill_assets/verify.py /path/to/snapshot.parquet`
  to check the source record without connecting to a network. The optional
  audit uses PyArrow. It is independent of the simulation runtime.
* The predecessor [OpenSWAG Pen](https://www.thingiverse.com/thing:948783)
  independently documents the same intended 3 and 4 mm mating diameters
  and a different barrel. No code or dimensions from that version are used.
  [BIC's 2023 report](https://mediabic.bic.com/image/upload/v1717428694/sustainability_report_5d03059fb6.pdf#page=16)
  documents adoption of the Cristal ballpoint family. There is no established
  adoption count for this specific custom barrel or identified BIC refill SKU.
  It remains a prototype pending a fitted physical sample.

| Feature | Drawing value in mm |
|---|---:|
| Barrel length and equilateral side | 100, 12 |
| Tube diameter and length | 3, 121 |
| Black shoulder diameter and length | 4, 10 |
| Diametral print allowance | 0.7 |
| Barrel bore and counterbore diameters | 3.7, 4.7 |
| Nominal radial clearance | 0.35 |

## Validation limits

The drawing specifies the clear tube and black plastic shoulder.
The metal point is outside the fit datum. The [published ballpoint cross section](https://patents.google.com/patent/JP4216109B2/en)
gives approximately 2.3 mm stock. A [medium 1 mm ball](https://cdn-s1.lyreco.com/staticswebshop/sds/ENSP/7530627.pdf#page=1)
is used as a visual reference. Our 6 mm exposed length, cone profile, tube
wall and ink fill are approximations. These details do not identify a
supplier drawing for the nib. The
shoulder enters from the tapered end after the long tube. At full depth
the tube exits the rear by 31 mm and the black shoulder is flush at
the front. Incorrect entry direction or pushing the body on the table
without inserting the shaft do not earn a seated result. The first
10 mm must be entered from the correct end after gripper contact.
A separate mid-stroke check and post-release dwell preclude success
from a pre-seated initial state. No kinematic mating constraint is used.

The section masses, inertias, friction, damping, seating tolerances and
dwell are provisional. The fit allows axial sliding. The task measures
insertion and short post-release stability, not a press fit or tensile
retention. No printed text or brand marks are present.

`bash milli python tools/check_refill.py` uses moving instruments in an independent
contact bench. The barrel and refill remain free. A fully inserted stick
must remain seated after the instruments are withdrawn. A 3 mm offset,
reverse approach and a push without opposing grip are negative controls.
The bench starts at the bore height. In the episode both objects lie
directly on the desk at their own resting heights.

## Exchange procedure

Both sticks use the same nominal drawing, collision profile and free
joints. The 4 mm and 104 mm ink columns distinguish the two in the
illustrative rendering. Their lengths and the rolling resistance are
simulation parameters. The ink does not flow. The rear 31 mm of exposed
tube allows a finger to push the old refill forwards. The example then
pinches the collar, pulls, regrips near the middle and withdraws the
stick completely through the front. It sets the spent stick on the
table on the other side of the barrel from the fresh one.

The detector requires a two-pad grip during passage of the old tube,
withdrawal beyond the front opening, release on the table away from
the other pieces and 120 ms of rest. It then checks the new cartridge
through the same entry, feed and seating sequence as the single phase.
Returning the spent stick, leaving the barrel empty or stopping the
new one short cannot satisfy the final conditions. No joint, external
force or snap lock holds a stick inside the bore.

For a reproducible example run `bash milli life demo change-refill <dir> --arm
piper --seed 20 --observation proprio`. Use fresh directories with
`--fault reuse` and `--fault empty` for the two negative controls.
For the single phase use `bash milli life demo refill <dir>` and `--fault short`.
