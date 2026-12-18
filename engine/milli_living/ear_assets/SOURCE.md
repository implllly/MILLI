# OpenEarable with a detachable silicone tip

* [OpenEarable 2.0.1 enclosure archive, official design files](https://open-earable.teco.edu/assets/blob/OpenEarable-Enclosure-2.0.zip).
  SHA-256 `390ab1501b92af084f0ac7ecf4fdc8e065560e48b0fb5ef5c69e75474b1cdfc7`.
  The front and back STEP files, identified independently by SHA-256 in
  [the reproducible conversion](../../../tools/prepare_earpiece.py), supply the
  housing and nozzle. The authors state that the 3D design files are [MIT](LICENSE.txt)
  in §4.2.1 of the paper below. No radio firmware is used.
* Tobias Röddiger, Michael Küttner, Philipp Lepold, Tobias King, Dennis Moschina,
  Oliver Bagge, Joseph A. Paradiso, Christopher Clarke and Michael Beigl,
  [OpenEarable 2.0, Figure 5, p. 15 and §4.2, pp. 15–16](https://publikationen.bibliothek.kit.edu/1000180676/159683121#page=15),
  2025, DOI [10.1145/3712069](https://doi.org/10.1145/3712069),
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
  The assembly drawing includes the separate silicone tip and sound screen.
  The authors specify an Anker Soundcore replacement tip. The CAD archive
  does not contain a mould drawing for that commercial part.

## Extraction and changes

Run `python tools/prepare_earpiece.py OpenEarable-Enclosure-2.0.zip` in an
environment with NumPy and cadquery-ocp. The two housings are triangulated,
with each surface's local transform and winding, to create `housing.npz`.
The parametric tip cross-section in [ear_section.py](../ear_section.py) is
a reconstruction from the published assembly drawing. Its adaptations are
available under CC BY 4.0. The author drawings are not reproduced here.

* Render page 15 with `pdftoppm -png -scale-to 5200 -f 15 -l 15 -x 520 -y 740 -W 540 -H 1010 -singlefile openearable.pdf figure5`.
  The 34.63 mm case projects about 453 pixels in this view. The tip root runs
  approximately from (159,834) to (254,913) in the same image, about 9.44 mm
  in diameter. Its rounded end is about 108 pixels down the local axis.
  Nominal height 8.22 mm. These are **projection estimates**, not tolerances.
* The 2.0.1 STEP outlet points along (−.00257, −.64674, .76271) near
  (8.377, 16.424, 18.134) mm. A section 0.4 mm below the end measures
  7.40 × 4.51 mm. At 2.4 mm it measures 6.40 × 4.51 mm. The moulded skirt
  uses the published silhouette. Inside, two inferred flexible lips spread
  separately on opposite sides of this actual step. Inner clearances, mass,
  friction, flexural parameters and thresholds are modelling decisions.
  No calibrated pull-off force, comfort, acoustic or electrical claims.
* The loose tip can lie upright, upside down or on its side. Both objects have
  six free degrees of freedom. Shell collisions use four convex exterior
  sections. The small acoustic cavity is closed for collision, open and
  meshed for appearance. Electronics and finish are illustrative.
* `bash milli python tools/check_ear_tip.py` checks loose starts, then only in a bench
  copy holds the housing, applies a finite sleeve load and releases it.
  These measurements test mechanical seating and rejection of lateral and
  angular errors. Without a gripper pickup they must give no task credit.
