# A free-standing, keyed cupboard door

This is an independently dimensioned reconstruction of two historical
designs. The new drawing in [cabinet_drawing.py](../cabinet_drawing.py)
is offered under [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).
The two historical drawings are openly readable. No contemporary security
product, production key geometry or exact manufacturer's fit is assumed.

## Drawings and adaptations

- Edwin W. Foster, *Carpentry and Woodwork*, 1910, chapter XL,
  [figure 194](https://www.gutenberg.org/cache/epub/43574/pg43574-images.html#fig194).
  This household cabinet uses a 14 inch interior width, half-inch side boards,
  6 inch depth and a 21 inch overall height. The frame shows two 2 inch stiles,
  a 10 × 12½ inch central panel and 2 and 2½ inch rails. MILLI applies a small
  door clearance. The back, panel mouldings, floor-standing side profile, knob
  replacement and butt hinges are simplified. The reconstruction sits on
  its own sides on a tiled entry floor. No wall fixings or weights are added.
  Image SHA-256 `c6f795b4a5667dcbdeb5ccc3b5adf0db6317603da0bb7c63b2a773f511b8a355`.
- Wilhelm Bachmann, [US 1,526,110, sheet 1 and description](https://patentimages.storage.googleapis.com/a7/62/fb/95809f9a477a2c/US1526110.pdf#page=1),
  10 February 1925. Figures 3–6 show a flat key, its turning guide and plates.
  Figures 7–11 give the opposite slides and two links on a common barrel.
  MILLI rotates the whole system in the door plane for horizontal operation
  in the lower rail. This is a change to the original top/bottom bolt layout.
  The active components, including the matched key, follow this one drawing.
  The pin and bar extensions are integrated into each sliding body. The case
  is opaque, and the interlocked parts only become visible inside the door.
  PDF SHA-256 `9549566029ffc498a5b555a042124799766b8b9d990f2e572c479d6aa666098b`.

## Assumptions and evidence

The 1925 sheet is not a dimensioned production tolerance drawing. We use
a nominal Ø25.56 mm bow and a 7.6 × 2.4 mm blade, with lengths scaled to suit
a 19.05 mm rail. The working clearances, shank registration, movement range,
spring constants, crank lengths, friction, radii and masses are modelling
choices. These two drawings document a common household action, without
establishing how many identical cabinets or mechanisms were manufactured.

The only two additional equality constraints are pin joints between the
rod ends and their respective sliding bolts. No joint connects the cabinet
to the floor, the key to the door or a finger to the key. The episode contains
no powered object motion or alignment controller. The key rests on the floor
on its own two faces. The score requires paired pad contact, lift, ordered
entry and seating, driven contact, clearance at both jambs, and opening.

Run `bash milli python tools/check_door_key.py` in the simulation environment. One
instrument compares identical opening loads with no key, with an unturned
key and with a turned key. A separate two-pad carriage starts 5 mm from
the slot holding a free key. Only the carriage receives its control loads.
Shallow engagement and excess jaw separation are negative controls. The
carriage never appears in a scene. These checks do not establish an
autonomous floor pickup or a success rate for a robot policy.
