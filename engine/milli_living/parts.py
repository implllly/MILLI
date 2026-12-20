"""Millimetre-scale drawing helpers. Convert to SI exactly once on MJCF export."""
import math
import numpy as np
from .roster import FIXED, PART, DETAIL, GUIDE, HANDS, add, quat, yaw


def body(parent, key, p, a=0., free=False):
    x = add(parent, "body", name=key, pos=np.array(p, float)*.001, quat=quat(yaw(a)))
    if free:
        add(x, "freejoint", name=key+"/free")
    return x


def inertia(node, mass, center, radii):
    # Principal radii of gyration, mm.
    add(node, "inertial", mass=mass, pos=np.asarray(center)*.001,
        diaginertia=np.square(radii)*mass*1.e-6)


def shape(node, typ, key, p, half, *, a=0., category=FIXED,
          mask=PART | DETAIL | HANDS, mu=.35, ref=.0015, condim=4, Q=None,
          spin=.00035, roll=.00002):
    return add(node, "geom", name=key, type=typ, size=np.array(half)*.001,
               pos=np.array(p)*.001, quat=quat(yaw(a) if Q is None else Q),
               contype=category, conaffinity=mask, group=3, mass=0, condim=condim,
               solref=(ref, 1.), solimp=(.96, .999, .00012), friction=(mu, spin, roll))


def box(node, key, p, size, **kw):
    return shape(node, "box", key, p, np.asarray(size)*.5, **kw)


def cylinder(node, key, p, radius, length, **kw):
    return shape(node, "cylinder", key, p, (radius, length*.5), **kw)


def arc(node, key, rin, rout, lo, hi, start=0., end=360., step=12., **kw):
    """Convex tangent patches. Radius is the inner tangent, angles in degrees."""
    count = math.ceil((end-start)/step)
    sweep = math.radians((end-start)/count)
    r = (rin+rout)*.5
    for j in range(count):
        a = math.radians(start)+(j+.5)*sweep
        box(node, f"{key}/{j}", (r*math.cos(a), r*math.sin(a), (lo+hi)*.5),
            (rout-rin, 2*r*math.tan(.5*sweep), hi-lo), a=a, **kw)


def table(world, z=0.):
    from engine.catalog import part
    geom = part("fixtures", "workbench").find("worldbody/body/geom")
    geom.set("pos", f"0.481 0 {(z-15)*.001:.15g}")
    world.append(geom)


def relative(d, parent, target):
    b, o = d.body(parent), d.body(target)
    R = b.xmat.reshape(3, 3).T
    return (R @ (o.xpos-b.xpos))*1000, R @ o.xmat.reshape(3, 3)


def azimuth(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def wrap(degrees):
    return (float(degrees)+180.) % 360.-180.


def offset(p, r, angle):
    a = math.radians(angle)
    return np.asarray(p)+np.array([r*math.cos(a), r*math.sin(a), 0])
