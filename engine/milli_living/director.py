"""Offline tripod selection. One static transform and lens per saved trace.

The video player loads this module only for a requested review. Rays use the
robot's render geometry, so a forearm passing through the proposed camera is
detected even when the two endpoint images are unobstructed.
"""
import math
import mujoco as mj
import numpy as np

from .replay import review_pose
from .roster import yaw


def landmarks(scene):
    """Small fixed work envelopes around the source(s) and mating features."""
    name, R = scene.category, yaw(scene.angle)
    regions = []
    if name == "photo":
        regions = [(scene.src, (32, 32, 44)), (scene.dst, (50, 37, 44))]
    if name == "buds":
        regions = [(s, (16, 16, 26)) for s in scene.src.values()]
        regions.append((scene.center, (42, 42, 62)))
    if name == "desk":
        regions = [(scene.base, (78, 25, 38)), (scene.src+R@[0, -87, 0], (27, 14, 30))]
    if name == "stapler":
        regions = [(scene.src, (18, 37, 22)), (scene.center, (16, 75, 30)),
                   (scene.center+R@[0, 92, 0], (16, 18, 94))]
    if name == "wardrobe":
        regions = [(scene.center+R@[0, 60, 0], (20, 81, 24)),
                   (scene.center+R@[-43, 14, 0], (19, 23, 20))]
    if name == "laundry":
        regions = [(scene.src, (24, 51, 22)), (scene.center, (24, 54, 27))]
    return np.array([np.asarray(c)+R@[x*s, y*t, z*u] for c, (x, y, z) in regions
                     for s in (-1., 1.) for t in (-1., 1.) for u in (0.,1.)])*.001


def candidates(scene):
    eye, at, focal = scene.review()
    v = np.subtract(eye, at)
    length = np.linalg.norm(v)
    r = np.linalg.norm(v[:2])
    corners = landmarks(scene)
    seen = []
    # The shelf, folded linen, backboard and washer lid are part of the
    # set, even where their top edges are outside the reachable work volume.
    max_x = dict(stapler=.619, wardrobe=.556, desk=.704, photo=.65,
                 buds=.693, laundry=.696)[scene.category]
    for a in [math.atan2(v[1], v[0]), .07, .42, -.36, .83, -.73,
              math.pi+.08, math.pi-.42, math.pi+.43, math.pi-.84, math.pi+.72]:
        for elevation in (1., .69):
            delta = np.array([r*math.cos(a), r*math.sin(a), v[2]*elevation])
            delta *= length/np.linalg.norm(delta)
            center = at+delta
            if center[0] > max_x or center[0] < .04:
                continue
            if scene.category == "buds" and (delta @ yaw(scene.angle))[0] >= -.08:
                # The raised lid would otherwise hide both wells.
                continue
            if scene.category == "laundry" and center[0] > .48 and center[1] < -.066:
                continue  # detergent bottle
            if any(np.linalg.norm(center-p) < .016 for p in seen):
                continue
            seen.append(center)
            preliminary = review_pose(center, at, focal)
            R = np.asarray(preliminary["R"])
            points = (corners-center) @ R
            if np.any(points[:, 2] >= -.04):
                continue
            limit = np.min(-points[:, 2, None]*np.array([16.7, 12.24]) /
                           np.maximum(np.abs(points[:, :2]), 1.e-8))
            f = min(limit, focal)
            cam = review_pose(center, at, f)
            cam["fstop"] = 16.
            # Each ray ends before the focus plane. Treat fingers either side
            # of the part more lightly than a close wrist obscuring the image.
            normal = np.array([[s*18./f, t*13.5/f, -1.]
                               for t in (-.66, -.33, 0., .33, .66)
                               for s in (-.8, -.4, 0., .4, .8)])
            rays = normal @ R.T
            rays /= np.linalg.norm(rays, axis=1, keepdims=True)
            yield cam, center, rays.ravel(), length, 1.-f/focal


def tripod(env, states):
    if hasattr(env.scene, "object_links"):
        from .domestic import review_candidates
        choices = list(review_candidates(env))
    else:
        choices = list(candidates(env.scene))
    m, d = env.m, mj.MjData(env.m)
    if not choices:
        raise ValueError("no suitable review camera")
    b = np.array([0, 0, 1, 0, 0, 0], np.uint8)
    dist = np.empty(25)
    ids = np.empty(25, dtype=np.int32)
    count = np.zeros((len(choices), len(states)))
    # Use the whole motion. No adjustment during playback.
    for i, q in enumerate(states):
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        for j, (_, p, rays, length, _) in enumerate(choices):
            mj.mj_multiRay(m, d, p, rays, b, True, -1, ids, dist, None, 25, length)
            close = (dist >= 0.) & (dist < length*.84)
            score = close.sum()+6*int(close[12])+3*np.count_nonzero(close[[7,11,13,17]])
            if np.any((dist >= 0.) & (dist < .046)):
                score += 100
            count[j, i] = score
    cost = np.array([c[-1]*24. for c in choices])
    cost += count.mean(axis=1)+.61*count.max(axis=1)+.36*np.percentile(count, 93, axis=1)
    return choices[int(np.argmin(cost))][0]
