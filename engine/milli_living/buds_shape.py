"""Shared millimetre sections for the collision and Cycles models.

The exterior envelope and nominal opening come from Apple's USB-C case
drawing. Interior sections, charging rails, soft tip and support clearances
are estimates for simulation. No Apple mesh or drawing is redistributed.
"""
from math import pi, radians, sin, cos, sqrt
import numpy as np

SIDES = (("L", 1), ("R", -1))
CASE_W, CASE_D, CASE_H = 60.62, 21.70, 45.21
DECK, HINGE, OPEN = 30.35, 9.42, radians(115.)
WELL, PITCH, STEM_X = 10.10, 21.65, -1.59
BASE_Z = 3.0
HEAD = (1.56, -3.67, 22.63)
EAR_RADII = (8.13, 8.47, 8.27)
# z, centre x, mirrored centre y, radii x and y.
FOOT = [(0., 0., 0., 2.16, 1.97), (.14, 0., 0., 2.60, 2.39),
        (.46, 0., 0., 3.01, 2.79), (.75, 0., 0., 3.13, 2.92),
        (1.25, 0., 0., 3.17, 2.95)]
STEM = [(1.25, 0., 0., 3.17, 2.95), (1.52, .01, .0, 3.24, 3.01),
        (10.9, .08, .055, 3.30, 3.07), (13.2, .18, .04, 3.42, 3.30),
        (15.8, .58, -.27, 3.82, 3.78), (18.4, 1.02, -.89, 4.78, 4.55),
        (21.3, 1.44, -1.60, 5.59, 5.38)]
TIP_MOUNT = (.98, -10.13, 21.50)
TIP_AXIS = (-.175, -.938, -.299)
# Turned silicone around an elliptical acoustic bore. Coordinates along the
# nozzle are local Z. The inner ring remains visible at the aperture.
SKIRT = [(3.35, .95), (4.47, 1.18), (5.32, 1.61), (5.82, 2.31),
         (5.96, 3.14), (5.88, 4.19), (5.60, 5.52), (5.01, 6.81),
         (4.34, 7.70), (3.73, 8.05), (3.08, 8.11), (2.63, 7.99),
         (2.45, 7.67), (2.40, 7.20), (2.37, 2.35), (2.77, 1.02)]
# height above metal band sole, centre x, outer and inner y, x radius,
# outer and inner rounded end extents. In the left well y is positive.
SOCKET = (
    (-.08, -1.59, 24.99, 18.31, 3.56, 3.31, 3.31),
    (10.7, -1.50, 25.22, 18.04, 3.84, 3.58, 3.58),
    (12.5, -1.42, 25.50, 17.67, 4.19, 3.90, 3.90),
    (13.7, -1.20, 25.78,  5.43, 5.08, 4.82, 4.90),
    (14.9,  -.45, 25.95,  3.32, 6.13, 5.71, 6.10),
    (16.7,  -.20, 26.22,  2.28, 7.25, 6.86, 6.74),
    (18.4,  -.13, 26.44,  1.99, 8.08, 7.23, 7.04),
    (DECK-WELL, -.12, 26.63, 1.75, 8.53, 7.44, 7.51),
)
# Recess in underside of lid. Heights here are relative to the lid seam.
CUP = ((0., -.06, 27.1, 1.12, 9.14, 8.7, 8.72),
       (4.8, -.06, 27., 1.31, 8.86, 8.58, 8.61),
       (8.1, -.06, 26.2, 2.0, 7.64, 8.08, 7.54),
       (10.6, -.06, 24.8, 3.22, 5.85, 5.77, 5.71),
       (11.42, -.06, 23.5, 4.7, 4.22, 4.35, 4.36))


def mirror(v, sign):
    return np.array((v[0], sign*v[1], v[2]), float)


def tip_pose(sign):
    z = mirror(TIP_AXIS, sign)
    z /= np.linalg.norm(z)
    y = np.cross(z, (1., 0., 0.))
    y /= np.linalg.norm(y)
    return mirror(TIP_MOUNT, sign), np.stack((np.cross(y, z), y, z), axis=1)


def circle_section(row, sign, n=32):
    z, x, y, a, b = row
    phi = np.arange(n)*(2.*pi/n)
    return np.stack([x+a*np.cos(phi), sign*y+b*np.sin(phi),
                     np.full(n, z)], axis=1)


def egg(n=40):
    # Near circular equator with a smoothly tapered crown.
    out = []
    for t in np.linspace(-pi*.5+.004, pi*.5-.004, n+1):
        s, r = sin(t), cos(t)
        out.append((HEAD[2]+EAR_RADII[2]*s, HEAD[0]-.31*s, HEAD[1]-.56*s,
                    EAR_RADII[0]*r, EAR_RADII[1]*r))
    return out


def well_section(row, sign, n=12):
    z, x, outer, inner, radius, a, b = row
    pts = []
    for cy, r, start in ((outer-a, a, 0.), (inner+b, b, pi)):
        for j in range(n+1):
            t = start+pi*j/n
            pts.append((x+radius*cos(t), sign*(cy+r*sin(t)), z))
    return np.asarray(pts if sign == 1 else pts[::-1])


def stadium(w, d, z, n=24):
    return well_section((z, 0., w/2, -w/2, d/2, d/2, d/2), 1, n)


def case_sections(lid=False, n=22):
    """Rounded back, front and cap, with a straight side band at the seam."""
    rim = 10.79 if lid else 10.85
    up = CASE_H-DECK if lid else DECK
    band = up-rim
    if lid:
        yield stadium(60.47, 2*rim, 0.)
    for i in range(n+1):
        t = (pi/2.-.002)*i/n
        z = band+rim*sin(t)
        d = 2*rim*cos(t)
        w = (60.47 if lid else CASE_W)-2*rim+2*rim*cos(t)
        yield stadium(w, d, z if lid else up-z)
    if not lid:
        # The caller orders stations by height.
        yield stadium(CASE_W, CASE_D, DECK-.13)
