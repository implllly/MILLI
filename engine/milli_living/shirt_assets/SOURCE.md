# Shirt closure prototype · reference drawings

The folded garment has one freely movable root. Two shoulder folds, two rolling
panels and independent placket folds carry the button and opening. The task
uses the first button below the collar. A second, passive button can obstruct
a fold. Only the upper buttonhole has yielding lips.

- [Simon shirt](https://freesewing.eu/docs/designs/simon/) by FreeSewing, [source archive](https://registry.npmjs.org/@freesewing/simon/-/simon-4.10.2.tgz), MIT. SHA-256 `817eab004f29bf19675976b2fa2511f4726599dd24f5f2280f1d8264f997f82b`. In version 4.10.2, see `src/options.mjs`, `src/back.mjs`, `src/buttonplacket.mjs` and `src/buttonholeplacket.mjs`. Evaluate the default 5% button and 8% buttonhole placket widths at an explicitly selected 400 mm neck. The local active section is 74 mm long. The centre-front neck-to-hips distance
  of 600 mm is a model input. The seven-button default spacing in
  `src/shared.mjs` gives 600 × (1 − 0.02) / 7 = 84 mm. The optional extra
  top button is disabled. From `src/collar.mjs` the stand is 32 mm, the
  collar width is 32 × 1.2 × 1.03 = 39.552 mm and the neck with ease is
  408 mm. A rolled ellipse and two curved leaves approximate this collar.
  The overall folded dimensions, shoulder turns, hem and wrinkle positions
  are custom modelling assumptions. The model does not reproduce the
  unrolled pattern, free sleeves, continuous fabric stretch or every button.
- [Parametric Button Generator, Metric Edition](https://www.thingiverse.com/thing:1729283) by thistof, CC BY. [Catalog and adoption](https://slisearch.com/en/models/ff77123f-05c4-482f-add8-edded709ed33). Retrieved original source text via the [Thingiverse OpenSCAD archive](https://huggingface.co/datasets/redcathode/thingiverse-openscad), row `thingiverse_id=1729283`, file `buttonmaker_01_metric.scad`. SHA-256 of the original UTF-8 scad field including file delimiters and line endings is `cc09b723df86632d9f445a3d4ee63daa91b031a6df69a7c83f04ff74c59db546`. The adapted model uses diameter 11, thickness 2, flatness 0, holecount 4, holespacing 4, lipsize 0. Hole diameter is 2 mm. Cycles includes the four through-holes and thread loops. Collision uses the disc and a thread pivot.

The 15 mm opening length, compressed fabric thickness, thread slack, stiffness, damping, travel, interference and retention thresholds are prototype assumptions. Two articulated lips replace a continuous woven slit. The straight regions have rigid inertia. The visual sewing marks, colours and table setting are illustrative. Starts include spread fronts and unbuttoned fronts draped across one another with
small independent offsets. The latter are released above the button and settle
under gravity. No guide, fixed strip or artificial press supports the shirt. The pattern snippet icons are not measurements.

## Resting fit and scoring

Revision `simon-folded-4` uses a 1.30 mm resting slit width for a 1.10 mm
diameter thread bundle. The 0.10 mm clearance on each side avoids
interpenetration when the lips lie flat. Each side has a passive hinge
and up to 5.94 mm nominal in-plane displacement to represent gathering.
The visible edge, woven stripe and overcasting follow the two physical lip
poses, with the deformation tapering at the bar tacks. Disc penetration over
0.25 mm at any integration step invalidates the attempt. These are assumptions
for a reduced-order textile model.

Entry requires prior pad contact, contact between the disc and a lip
below the facing mid-plane, and bending of the slit. Passage requires
the lowest edge of the tilted disc to clear the upper cloth surface
while its sewn base remains behind the lower surface. At retention the
detector also checks the projected thread bundle at the slit, the heights
of the two folding edges, and a 0.03 mm allowance for numerical contact.
The plackets must remain still after all hand contact with the garment ends for 200 ms.

Run `bash milli python tools/check_shirt.py` from the repository root.
Sixteen draped starts check gravity and initial clearance. A separate whole
garment test checks a pre-threaded pose under gravity for 600 ms. It remains
seated but may not score. The free-drop tests isolate the same sewn panels
from the rest of the garment and compare centred and offset openings.
Separate prescribed contact samples test the observer, including a
partially exposed disc and a tilted rim. For a separate full joint example run
`bash milli life demo shirt-button trials/shirt` then
`bash milli life audit trials/shirt`. Its Piper example starts with overlapping
fronts at seed 41. The control `--fault press` omits the lateral spreading stroke.
The example does not solve the wider spread layouts.
