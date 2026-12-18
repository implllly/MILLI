# Sandwich bag with a single interlocking channel

The editable, millimetre-scale [section drawing](../zip_section.py) is released
under [CC0](https://creativecommons.org/publicdomain/zero/1.0/). It is an
independent reconstruction of a historical, publicly documented production
profile. No modern supplier CAD or brand artwork is included.

* Source: United States Patent and Trademark Office, [US 4,795,269, 3 Jan 1989,
  Figs. 1 through 4, Table I and the control specimen](https://patents.google.com/patent/US4795269A/en).
  [Original sheets](https://patentimages.storage.googleapis.com/43/08/6f/2d827261f4a774/US4795269.pdf).
  The prior-art control specimen is the commercially available Union Carbide
  SNAP LOCK polyethylene track, not the arrow-shaped fifth comparison. The
  diagram shows male outward hooks, female inward hooks, separate flanges,
  side welds and a folded base. The measured inside and outside hook lengths
  are 6 and 5 mil (0.1524 and 0.1270 mm). The figure gives 60–85 mil
  closed height and 95–125 mil transverse width. We selected 70 × 110 mil
  within those ranges, 1.778 × 2.794 mm. The web centres, lip radii, slopes,
  snap clearance and deformation parameters are estimates. See also the
  [USPTO publication terms](https://www.uspto.gov/terms-use-uspto-website).
* The 6½ × 5⅞ inch [sandwich bag size](https://mms.mckesson.com/product/1131075/Essendant-CoUnited-Stationers-SJN682255)
  and [30 μm film gauge](https://www.hummelsop.com/ziploc-and-reg-sandwich-bags-5-87-width-x-6-50-length-x-1-20-mil-30-micron-thickness-clear-school-park-sandwich-snack-office-commercial-healthcare-industrial-food-hospital-500-cart--2)
  are common contemporary stock dimensions. They define the size of this
  parametric pouch, not proof of the modern product's internal profile.
* Empty bag only. Both films outside the mouth share a thin movable collision
  body. Side welds, folds, translucent film, writing panel and grip ridges
  are appearance features. The upper film follows the actual local heights.
  There is no fixed pressing rail. The 157.1 mm active span has 17 sections
  at 9.241 mm pitch, each with two flexing lips plus normal and shear motion.
  Generalized inertia and damping regularize the fast return motion of the
  plastic. No force or leak calibration has been carried out. Scores cannot
  identify a defect shorter than a station or certify a hermetic seal.
* `bash milli python tools/check_zip_bag.py` uses a separate removable pressing head.
  Each trial omits the centre, finishes it and then spreads the local hooks
  again. A station must have been contacted and flexed on both sides. The
  score requires all stations to remain caught after withdrawal. The order of
  pressing is unrestricted.
