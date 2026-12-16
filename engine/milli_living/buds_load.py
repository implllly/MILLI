"""A passive, bounded interaction model. None of the defaults is a measurement.

Axes: gap increases on extraction, angle increases on opening. Scalar curves
are the signed loads a gauge must apply against the internal interaction.
SI in dynamics. Force-table abscissae in mm, hinge data in deg and mN m.
"""
import bisect
import copy
import hashlib
import json
import math
import numbers

import mujoco as mj
import numpy as np

from .buds_shape import SIDES, PITCH, STEM_X, WELL, OPEN

SCHEMA = "milli.ap2.usbc.contact.v1"
# A rapidly decaying force table plus a separate dissipative branch.
# The last point closes both the energy and force at the support boundary.
GAPS = [0., .15, .35, .6, .9, 1.3, 1.8, 2.4, 3.2, 4.2, 5.6, 7., 9., 12.]
ANGLES = [0., 1., 2., 3., 5., 8., 12., 17., 24., 33., 44., 56., 68., 81., 93., 104., 111., 115.]
BUD = dict(gap_mm=GAPS, pull_N=[.405,.382,.353,.316,.276,.232,.183,.139,.096,.062,.034,
                                 .018,.005,0.], loss_N=[0.]*len(GAPS))
LID = dict(angle_deg=ANGLES, torque_mNm=[10.2,8.76,7.30,6.06,4.30,2.76,1.8,1.25,.92,.66,
                                          .44,.20,-.19,-.61,-.98,-1.31,-1.56,-1.70],
           loss_mNm=[.12]*len(ANGLES))
LIMITS = {
    # Intended adjustment intervals for this solver, not tolerance data.
    "radius_mm": (3.6, 1., 9.),
    "tab_N_m": (185., 20., 500.), "tab_Ns_m": (.116, .005, .7),
    "tab_mu": (.17, .01, .55), "tab_preload_mm": (.032, 0., .12),
    "tip_N_m": (290., 25., 1200.), "tip_Ns_m": (.27, .01, 1.),
    "hinge_viscous_mNms": (.102, .01, 1.),
    "dock_N_m": (7100., 600., 30000.), "dock_Nm_rad": (1.84, .25, 10.),
}
REFERENCE = dict(schema=SCHEMA, source="unmeasured-prior", L=BUD, R=copy.deepcopy(BUD), lid=LID,
                 **{k: v[0] for k, v in LIMITS.items()})
EPS_V = .004                 # m/s, regularizes the direction-dependent term
EPS_W = .18                  # rad/s
MAGNET = (.78, -2.65, 15.44)  # nominal attraction centre on the earpiece


def scalar(v, bounds, name):
    if (isinstance(v, bool) or not isinstance(v, numbers.Real)
            or not math.isfinite(v) or not bounds[0] <= v <= bounds[1]):
        raise ValueError(f"{name} must be finite in {bounds}")
    return float(v)


def profile(raw=None):
    v = copy.deepcopy(REFERENCE if raw is None else raw)
    provenance = v.pop("fits", None) if isinstance(v, dict) else None
    if (not isinstance(v, dict) or v.keys() != REFERENCE.keys() or v["schema"] != SCHEMA
            or v["source"] not in ("unmeasured-prior", "adjusted", "fit", "synthetic-fit")):
        raise ValueError("invalid AirPods Pro 2 contact profile")
    if provenance is not None:
        if not isinstance(provenance, dict) or not provenance or set(provenance)-{"L", "R", "lid"}:
            raise ValueError("invalid fit provenance")
        for k, record in provenance.items():
            if (not isinstance(record, dict) or set(record) != {"source", "run_sha", "samples_sha"}
                    or record["source"] not in ("instrument", "synthetic")):
                raise ValueError("invalid source for "+k)
            for name in ("run_sha", "samples_sha"):
                item = record[name]
                if (not isinstance(item, str) or len(item) != 64
                        or any(s not in "0123456789abcdef" for s in item)):
                    raise ValueError("invalid fit digest for "+k)
        v["fits"] = provenance
    if v["source"] in ("fit", "synthetic-fit"):
        if not provenance or ("synthetic-fit" == v["source"]) != any(
                r["source"] == "synthetic" for r in provenance.values()):
            raise ValueError("fit source must match the retained gauge records")
    for k, (_, a, b) in LIMITS.items():
        v[k] = scalar(v[k], (a, b), k)
    for side in ("L", "R", "lid"):
        tab = v[side]
        names = list(REFERENCE[side])
        if not isinstance(tab, dict) or tab.keys() != set(names):
            raise ValueError("wrong curve fields for "+side)
        x, y, z = names
        hinge = side == "lid"
        xmax = 115. if hinge else 12.
        spans = ((0., xmax), (-12., 35.) if hinge else (0., 1.8),
                 (0., 1.4 if hinge else .12))
        for name, span in zip(names, spans):
            vs = tab[name]
            if not isinstance(vs, list) or not 3 <= len(vs) <= 512:
                raise ValueError("expected a 3–512 point table for "+name)
            tab[name] = [scalar(f, span, name) for f in vs]
        if not (len(tab[x]) == len(tab[y]) == len(tab[z])
                and tab[x][0] == 0. and tab[x][-1] == xmax
                and min(np.diff(tab[x])) >= (.1 if hinge else .02)):
            raise ValueError("curve must be ordered and cover [0, %g]"%xmax)
        if not hinge and (tab[y][-1] or tab[z][-1] or any(np.diff(tab[y]) > 1e-10)):
            raise ValueError("attraction must decay to zero and end with zero loss")
    if v["source"] == "unmeasured-prior" and v != REFERENCE:
        v["source"] = "adjusted"
    return v


def checksum(v):
    return hashlib.sha256(json.dumps(v, sort_keys=True,
                          separators=(",", ":"), allow_nan=False).encode("ascii")).hexdigest()


def cross(a, b):
    return np.array([a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]])


def value(t, x, y):
    if t <= x[0]:
        return y[0]
    if t >= x[-1]:
        return y[-1]
    j = bisect.bisect_right(x, t)
    return y[j-1]+(t-x[j-1])*(y[j]-y[j-1])/(x[j]-x[j-1])


class Well:
    """Radial force from the gradient of one potential, not a centre-seeking servo.

    U = -exp(-r² / 2σ²) ∫_gap^12 pull(s) ds. A smooth finite-size extension
    removes the singularity behind the attraction centre. Dissipation opposes
    relative motion and contributes no energy when the bodies are at rest.
    """
    def __init__(self, cfg, k):
        tab = cfg[k]
        self.g = tab["gap_mm"]
        self.a = tab["pull_N"]
        self.b = tab["loss_N"]
        self.inv = 1./cfg["radius_mm"]**2
        area = [(y+x)*.5*h for x, y, h in zip(self.a, self.a[1:], np.diff(self.g))]
        self.e = np.r_[np.cumsum(area[::-1])[::-1], 0.]

    def axial(self, g):
        if g >= self.g[-1]:
            return 0., 0., 0.
        if g < 0.:
            return self.a[0], self.b[0], self.e[0]-g*self.a[0]
        i = bisect.bisect_right(self.g, g)
        dx = self.g[i]-g
        u = dx / (self.g[i]-self.g[i-1])
        a = self.a[i]+(self.a[i-1]-self.a[i])*u
        b = self.b[i]+(self.b[i-1]-self.b[i])*u
        return a, b, self.e[i]+.5*(a+self.a[i])*dx

    def at(self, delta, speed):
        x, y, g = delta
        # A well pole lies 2 mm below the body attraction centre. Continue the
        # potential evenly across its plane and round the cusp for g < -1 mm.
        u = g+2.
        h = abs(u)-2. if abs(u) >= 1. else .5*u*u-1.5
        s = max(-1., min(u, 1.))
        a, b, area = self.axial(h)
        factor = math.exp(-.5*(x*x+y*y)*self.inv)
        fr = -factor*area*self.inv
        pull = s*a*factor
        loss = -b*factor*math.tanh(speed/EPS_V)
        return np.array((x*fr, y*fr, -pull+loss)), pull, loss, -factor*area


def hinge(cfg, angle, speed):
    lid = cfg["lid"]
    x = lid["angle_deg"]
    a = math.degrees(angle)
    elastic = -value(a, x, lid["torque_mNm"])
    loss = -value(a, x, lid["loss_mNm"])*math.tanh(speed/EPS_W)
    return elastic, loss


def point_speed(m, d, body, p):
    c = d.cvel[body]
    return c[3:]+cross(c[:3], p-d.subtree_com[m.body_rootid[body]])


def columns():
    names = ["time_s", "lid_deg", "lid_rad_s", "lid_elastic_mNm", "lid_loss_mNm",
             "lid_viscous_mNm", "lid_robot_mNm", "lid_collision_mNm", "dock_z_mm"]
    for k, _ in SIDES:
        names.extend(k+"_"+key for key in (
            "gap_mm", "lateral_mm", "pull_N", "loss_z_N", "mag_x_N", "mag_y_N",
            "tab0_mm", "tab1_mm", "tab0_N", "tab1_N", "tip_mm", "robot_x_N",
            "robot_y_N", "robot_z_N", "grip_sum_N", "socket_z_N", "lid_z_N"))
    names.extend(("lid_robot_x_N", "lid_robot_y_N", "lid_robot_z_N", "case_robot_sum_N",
                  "dock_x_mm", "dock_y_mm", "dock_angle_rad"))
    return tuple(names)


class ContactDynamics:
    """Apply internal loads after kinematics, before solving the contacts.

    Uses split stepping per environment. No global callback or overwriting
    forces supplied by other components. Logs refer to the start of an
    integration interval and its solved contacts, not an interpolated pose.
    """
    def __init__(self, m, cfg):
        self.cfg = cfg
        self.case = m.body("case").id
        self.lid = m.body("lid").id
        self.lid_joint = m.joint("lid/hinge").id
        self.q = m.jnt_qposadr[self.lid_joint]
        self.v = m.jnt_dofadr[self.lid_joint]
        self.buds = tuple(m.body("bud_"+k).id for k, _ in SIDES)
        self.tips = tuple(m.body("tip_"+k).id for k, _ in SIDES)
        self.parts = {b: i for i, pair in enumerate(zip(self.buds, self.tips)) for b in pair}
        self.tabs = tuple(tuple(m.body(f"spring_{k}{j}").id for j in range(2)) for k, _ in SIDES)
        self.tabq = [[m.jnt_qposadr[m.body_jntadr[x]] for x in pair] for pair in self.tabs]
        self.fq = [m.jnt_qposadr[m.body_jntadr[x]] for x in self.tips]
        self.metal = [m.geom(k+"/terminal").id for k, _ in SIDES]
        self.wells = [Well(cfg, k) for k, _ in SIDES]
        self.magnets = [np.multiply(MAGNET, [1., sg, 1.])*.001 for _, sg in SIDES]
        self.seats = [np.array([STEM_X, sg*PITCH, WELL])*.001 for _, sg in SIDES]
        self.poles = [p+q for p, q in zip(self.seats, self.magnets)]
        self.dock = None if m.body_jntnum[self.case] == 0 else m.jnt_qposadr[m.body_jntadr[self.case]]
        self.logs = []
        self.head = columns()
        self.band_N = np.zeros((2, 2))
        self.base_z = m.body_pos[self.case, 2]
        self.buf = np.zeros(6)
        self.zero = np.zeros(3)
        self.external = frozenset(int(i) for i in np.where(m.geom_contype & 48)[0])
        self.last = np.zeros(len(self.head))
        self.peak = np.zeros_like(self.last)

    def envelope(self):
        """Episode peaks over all integrated steps, excluding reset settling.

        These are benchmark travel and load guards, not damage thresholds
        or manufacturer ratings. Pinch is the sum over both contacts.
        """
        p = self.peak
        peaks = dict(grip_N=max(p[23], p[40]), case_N=p[46],
                     lid_mNm=p[6], dock_mm=max(p[8], p[47], p[48]),
                     dock_rad=p[49])
        limits = dict(grip_N=56., case_N=20., lid_mNm=90., dock_mm=2., dock_rad=.074)
        exceeded = [k for k in limits if peaks[k] >= limits[k]]
        return dict(peak=peaks, limits=limits, exceeded=exceeded, valid=not exceeded)

    def _loads(self, m, d):
        R = d.xmat[self.case].reshape(3, 3)
        origin = d.xpos[self.case]
        row = np.zeros(len(self.head))
        w, a = d.qvel[self.v], d.qpos[self.q]
        elastic, friction = hinge(self.cfg, a, w)
        row[1:6] = math.degrees(a), w, elastic, friction, -self.cfg["hinge_viscous_mNms"]*w
        row[8] = (origin[2]-self.base_z)*1000
        if self.dock is not None:
            row[47:49] = d.qpos[self.dock:self.dock+2]*1000
            row[49] = np.max(np.abs(d.qpos[self.dock+3:self.dock+6]))
        d.qfrc_applied[self.v] += (elastic+friction)*.001
        for i, b in enumerate(self.buds):
            offset = 9+17*i
            p = d.xpos[b]
            local = R.T@(p-origin)
            sole = (local-self.seats[i])*1000
            row[offset:offset+2] = sole[2], math.hypot(*sole[:2])
            row[offset+6:offset+8] = d.qpos[self.tabq[i]]*1000
            row[offset+10] = d.qpos[self.fq[i]]*1000
            # Both physical magnets act on either earpiece, including a
            # swapped one. No nominal side, action phase or score gates them.
            if abs(local[0]) > .055 or abs(local[2]) > .060 or abs(local[1]) > .075:
                continue
            point = p+d.xmat[b].reshape(3, 3)@self.magnets[i]
            rel = R.T@(point-origin)
            dv = R[:, 2]@(point_speed(m, d, b, point)-point_speed(m, d, self.case, point))
            for j, pole in enumerate(self.poles):
                delta = (rel-pole)*1000
                if delta[2] >= 12. or delta[2] <= -16.:
                    continue
                f, mag, loss, _ = self.wells[j].at(delta, dv)
                row[offset+2:offset+6] += mag, loss, f[0], f[1]
                load = R@f
                # Equal/opposite at a common world point preserves the
                # reaction moment on a movable charging case.
                mj.mj_applyFT(m, d, load, self.zero, point, b, d.qfrc_applied)
                mj.mj_applyFT(m, d, -load, self.zero, point, self.case, d.qfrc_applied)
        return row

    def _contacts(self, m, d, row):
        self.band_N[:] = 0.
        orientation = d.xmat[self.case].reshape(3, 3).T
        for j, (ga, gb) in enumerate(d.contact.geom):
            a, b = m.geom_bodyid[ga], m.geom_bodyid[gb]
            if (a not in self.parts and b not in self.parts and self.lid not in (a, b)
                    and self.case not in (a, b)):
                continue
            c = d.contact[j]
            if c.efc_address < 0:
                continue
            mj.mj_contactForce(m, d, j, self.buf)
            F = c.frame.reshape(3, 3).T @ self.buf[:3]
            for obj, geom, other, other_geom, sign in ((a, ga, b, gb, -1.), (b, gb, a, ga, 1.)):
                hand = other_geom in self.external
                if obj in (self.case, self.lid) and hand:
                    row[46] += self.buf[0]
                if obj == self.lid:
                    if hand:
                        row[43:46] += sign*(orientation@F)
                    torque = (cross(c.pos-d.xanchor[self.lid_joint], F)
                              +c.frame.reshape(3, 3).T@self.buf[3:])
                    row[6 if hand else 7] += sign*1000*(torque @ d.xaxis[self.lid_joint])
                if obj not in self.parts:
                    continue
                i = self.parts[obj]
                u = 9+17*i
                f = (orientation@F)*sign
                if other in self.tabs[i] and geom == self.metal[i]:
                    q = self.tabs[i].index(other)
                    self.band_N[i, q] += self.buf[0]
                    row[u+8+q] += self.buf[0]
                if hand:
                    row[u+11:u+14] += f
                    row[u+14] += self.buf[0]
                elif other == self.lid:
                    row[u+16] += f[2]
                elif other == self.case or any(other in tabs for tabs in self.tabs):
                    row[u+15] += f[2]

    def step(self, m, d, steps=1, log=True):
        for _ in range(steps):
            mj.mj_step1(m, d)
            saved = d.qfrc_applied.copy()
            try:
                row = self._loads(m, d)
                mj.mj_step2(m, d)
            finally:
                d.qfrc_applied[:] = saved
            self._contacts(m, d, row)
            row[0] = len(self.logs)*m.opt.timestep
            self.last = row
            if log:
                np.maximum(self.peak, np.abs(row), out=self.peak)
                self.logs.append(row)
