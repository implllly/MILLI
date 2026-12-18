"""Single-arm simulation camera bracket at the registered optical centre.
A fixed installation datum on the electronics bench. No layout is accepted by this module.
"""

import numpy as np
from scipy.spatial.transform import Rotation
from ethernet.mechanics import node, fmt, mm
from openports.scene import BASE
from throughhole.model import ALL, BOARD

CARRIER = 'base-post-electronics-v1'


def orient(doc, arm):
    """Add the housing at the registered head pose without moving the camera."""
    base = np.array(BASE[arm])
    parent = doc.find('./worldbody/body')
    cam = parent.find("camera[@name='head']")
    eye = np.fromstring(cam.get('pos'), sep=' ') * 1e3 + base
    right, up = np.fromstring(cam.get('xyaxes'), sep=' ').reshape(2, 3)
    R = np.stack((right, up, np.cross(right, up)), axis=1)

    def body(label, p, size, axes=None, colour=(0.23, 0.25, 0.26)):
        kw = {}
        if axes is not None:
            kw['quat'] = np.roll(Rotation.from_matrix(axes).as_quat(), 1)
        node(
            parent,
            'geom',
            name='mast_' + label,
            type='box',
            pos=mm(p - base),
            size=mm(size) * 0.5,
            mass=0.0,
            group=2,
            contype=BOARD,
            conaffinity=ALL,
            rgba=(*colour, 1.0),
            **kw,
        )

    # Sensor window is on the face immediately in front of its housing.
    body('case', eye + R[:, 2] * 11.25, [49.0, 23.0, 22.0], R, (0.075, 0.08, 0.09))
    cradle = eye + R @ np.array([0.0, -13.5, 12.0])
    body('cradle', cradle, [51.0, 4.0, 23.0], R, (0.46, 0.49, 0.5))
    post = cradle - np.array([0.0, 0.0, 1.0])
    z0 = base[2]
    if arm == 'panda':
        body('foot', np.r_[post[:2], 2.5], [32.0, 36.0, 5.0])
    else:
        # Tongue is bolted to the flange and carries the cantilever outside its edge.
        body('foot', np.r_[post[0] - 3.0, post[1] + 12.0, z0 + 2.5], [36.0, 53.0, 5.0])
    h = post[2] - z0 - 5.0
    assert h > 35.0
    body('stem', np.r_[post[:2], z0 + 5.0 + 0.5 * h], [12.0, 12.0, h])
    return R
