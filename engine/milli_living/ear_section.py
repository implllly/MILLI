"""OpenEarable section datums (mm) and reconstructed small silicone tip.

See ear_assets/SOURCE.md for the drawing scale and reconstructed features.
"""

import numpy as np

ORIGIN = np.array([8.37663, 16.42381, 18.13416])
CENTER = np.array([8.322, 17.294, -4.1])
OUT = np.array([-0.00257, -0.64674, 0.76271])
OUT /= np.linalg.norm(OUT)
Y = np.cross(OUT, [1.0, 0.0, 0.0])
Y /= np.linalg.norm(Y)
AXES = np.column_stack((np.cross(Y, OUT), Y, OUT))
# A section through the CC BY exploded drawing. The rear end is open.
LENGTH = 8.22
SKIRT = [
    (4.014, 0.025),
    (4.53, 0.025),
    (4.68, 0.085),
    (4.715, 0.23),
    (4.715, 4.52),
    (4.68, 5.13),
    (4.51, 5.88),
    (4.22, 6.52),
    (3.86, 7.05),
    (3.4, 7.54),
    (2.84, 8.02),
    (2.55, 8.21),
    (2.33, 8.22),
    (2.14, 8.11),
    (2.05, 7.87),
    (2.09, 5.87),
    (2.25, 4.74),
    (2.39, 4.24),
    (2.51, 4.10),
    (3.25, 3.97),
    (3.96, 3.90),
    (4.09, 0.28),
]
