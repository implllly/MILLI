# Matching key, flexible latch and hinged box

[Hinged Chest with Working Lock, DrLex](https://github.com/DrLex0/print3D-hinged-locked-treasure-chest/tree/36c6c585fdd85482ad17b132da84be9e6bab284b/Scaled200Pct),
based on [athey's original case](https://www.thingiverse.com/thing:27635) with
[devonjones' wood relief](https://www.thingiverse.com/thing:1585586).
The [author's README](https://github.com/DrLex0/print3D-hinged-locked-treasure-chest/blob/36c6c585fdd85482ad17b132da84be9e6bab284b/README.md)
refers to [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/).
The repository ships [CC BY-SA 4.0](LICENSE.md). Both notices are retained.
MILLI's adaptations of these drawings are distributed under CC BY-SA 4.0.

Use the five separate **Size200** drawings supplied by the author. No uniform
scale is applied to the small case. The author photographed and tested the
smaller version and specifically notes that the larger version was not print
tested by them. No claim of real-world reliability or security is made.

Run `bash milli python tools/prepare_lockbox.py path/to/Scaled200Pct` to check all
five original SHA-256 hashes and rebuild `details.npz`. It retains the full
triangulations, re-indexes coincident vertices, swaps latch axes with winding
correction, and translates the round key tip to the origin. The enclosure
measures 151.53 × 101.01 × 115.49 mm including the hinge. The key is 54.468 mm
long, with a Ø32 mm head. The front opening is centred at Z = 43 mm. Two
separate bearing surfaces and a 4.68 mm deep tooth interact with the lower
latch. The upper hook and lid rotate together about the rear hinge. Appearance
uses a painted strap finish, a warm wood tone and metallic paint on the key.

The physics model uses a cylinder for the faceted key shaft, a solid pickup
disc for the bow, convex shapes for the hooks, a single bending mode for the
cantilever and stepped lid collision surfaces. The little key-ring hole and
wood relief are visual. Printed masses, flexural stiffness, friction and the
motion thresholds are simulation assumptions. The loose body can slide,
roll or tip over. No wall fixture, auxiliary key holder, powered lock action,
lid-opening spring or catch-release event is added.

`bash milli python tools/check_lockbox.py` uses a separate test instrument to turn
the key and measures opening under the same applied torque with and without
tooth contact. No such instrument is present in the benchmark. The test
does not certify a policy. This is a keepsake box, not a household door.
