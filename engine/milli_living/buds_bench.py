"""Paired gauge sweeps for the AirPods Pro 2 case, independent of a policy.

Only this instrument fixture prescribes a motion. Task trajectories use
the unmodified drives, free bodies and physical contact solver. Each gauge
reports applied loads, positive in extraction or opening, including weight.
"""
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .parts import body, add
from .buds import appliance, earpiece
from .buds_shape import PITCH, STEM_X, WELL, SIDES, OPEN
from .buds_load import ContactDynamics, EPS_W, EPS_V, checksum, profile, scalar
from .roster import DT

# Exclude hard stops and the switch from stiction at reversal.
GAP_RANGE = (.060, 12.)
ANGLE_RANGE = (.5, 114.5)
BRANCHES = (("L", "pull"), ("L", "insert"), ("R", "pull"), ("R", "insert"),
            ("lid", "open"), ("lid", "close"))
FIELDS = ("run", "source", "part", "direction", "speed_mm_s", "gap_mm", "gauge_N",
          "speed_deg_s", "angle_deg", "gauge_mNm")


def fixture(cfg):
    """Build the same charging case with virtual gauges on its centre lines."""
    root = ET.Element("mujoco")
    add(root, "compiler", angle="radian", autolimits="true")
    add(root, "option", timestep=DT, integrator="implicitfast", cone="elliptic", impratio=12,
        iterations=42, tolerance=1.e-10, gravity=(0., 0., -9.81))
    world = add(root, "worldbody")
    case = body(world, "case", (0., 0., 0.))
    appliance(root, case, cfg, bench=True)
    for k, sg in SIDES:
        link = body(world, "bud_"+k, (STEM_X, sg*PITCH, WELL))
        add(link, "joint", name=k+"/gauge", type="slide", axis="0 0 1", armature=1.)
        earpiece(root, link, k, sg, cfg)
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    dynamics = ContactDynamics(m, cfg)
    m.dof_armature[dynamics.v] = .01
    mj.mj_setConst(m, mj.MjData(m))
    return m, dynamics


def sweep(cfg, mm_s=10., deg_s=60.):
    """Return [position, applied load, mechanical baseline] in traversal order.

    All non-instrumented joints evolve normally. The high inertia of the
    instruments keeps their velocities effectively prescribed in the contact
    solve. The reported reaction removes inertia along the three driven axes,
    retains cross-axis terms, weight and measured contact resistance.
    """
    cfg = profile(cfg)
    mm_s = scalar(mm_s, (2., 50.), "mm_s")
    deg_s = scalar(deg_s, (10., 180.), "deg_s")
    m, sensor = fixture(cfg)
    joints = [m.joint(k+"/gauge").id for k, _ in SIDES]+[sensor.lid_joint]
    q, v = m.jnt_qposadr[joints], m.jnt_dofadr[joints]
    inertial = np.empty(m.nv)
    result = {}
    for lid in (False, True):
        lo, hi = ANGLE_RANGE if lid else GAP_RANGE
        speed = deg_s if lid else mm_s
        n = math.floor((hi-lo)/(speed*DT))
        for outward in (True, False):
            d = mj.MjData(m)
            pos = (lo if outward else hi)
            vel = speed if outward else -speed
            pts = np.zeros((n+1, 3 if lid else 5))
            for i in range(-160, n+1):
                x = pos+max(i, 0)*DT*vel
                d.qpos[q] = ((.045, .045, math.radians(x)) if lid else
                             (.001*x, .001*x, OPEN-.002))
                d.qvel[v] = ((0., 0., math.radians(vel)) if lid else
                             (.001*vel, .001*vel, 0.)) if i >= 0 else 0.
                d.qfrc_applied[:] = 0.
                mj.mj_step1(m, d)
                sensor._loads(m, d)
                mj.mj_step2(m, d)
                if i < 0:
                    continue
                # M a = applied + passive + constraint - bias + gauge.
                acc = d.qacc.copy()
                acc[v] = 0.
                mj.mj_mulM(m, d, inertial, acc)
                base = (inertial+d.qfrc_bias-d.qfrc_passive-d.qfrc_constraint)[v]
                gauge = base-d.qfrc_applied[v]
                if lid:
                    pts[i] = x, gauge[2]*1.e3, base[2]*1.e3
                else:
                    pts[i] = x, gauge[0], base[0], gauge[1], base[1]
            if d.warning.number.any() or not np.isfinite(pts).all():
                raise FloatingPointError("unstable gauge sweep")
            if lid:
                result["lid", "open" if outward else "close"] = pts
            else:
                for j, (k, _) in enumerate(SIDES):
                    result[k, "pull" if outward else "insert"] = pts[:, [0, 1+2*j, 2+2*j]]
    return result


def speeds(mm_s, deg_s):
    return dict(mm_s=scalar(mm_s, (2., 50.), "mm_s"),
                deg_s=scalar(deg_s, (10., 180.), "deg_s"))


def write_csv(path, curves, rates, run="virtual", source="synthetic"):
    """Use the exact same convention for blank templates and simulation."""
    with Path(path).open("x", newline="", encoding="utf-8") as f:
        out = csv.writer(f)
        out.writerow(FIELDS)
        for key in BRANCHES:
            if curves is not None and key not in curves:
                continue
            lid = key[0] == "lid"
            if curves is None:
                x = np.linspace(*ANGLE_RANGE, 115) if lid else np.r_[
                    np.linspace(.06, 1., 48), np.linspace(1.1, 12., 110)]
                if key[1] in ("insert", "close"):
                    x = x[::-1]
                points = zip(x, [None]*len(x))
            else:
                points = curves[key][:, :2]
            for x, y in points:
                values = [rates["deg_s" if lid else "mm_s"], f"{x:.9g}",
                          "" if y is None else f"{y:.12g}"]
                blank = [""]*3
                out.writerow([run, source, *key]+(blank+values if lid else values+blank))


def read_csv(path):
    """A single run with both signed sweeps for each included component."""
    raw = Path(path).read_bytes()
    reader = csv.reader(io.StringIO(raw.decode("utf-8-sig"), newline=""), strict=True)
    if next(reader, []) != list(FIELDS):
        raise ValueError("use the header from template.csv and explicit SI-derived units")
    ids, sources = set(), set()
    rates = {"mm_s": set(), "deg_s": set()}
    arrays = {k: [] for k in BRANCHES}
    for i, row in enumerate(reader, start=2):
        if len(row) != len(FIELDS):
            raise ValueError(f"row {i} has missing or extra fields")
        run, source, part, direction, *values = [s.strip() for s in row]
        if (not run or run == "replace-me" or len(run) > 100 or
                source not in ("instrument", "synthetic") or (part, direction) not in arrays):
            raise ValueError(f"invalid run, source, part or direction at row {i}")
        ids.add(run)
        sources.add(source)
        lid = part == "lid"
        if any(values[:3] if lid else values[3:]):
            raise ValueError(f"left and right use N, lid uses mN m, see row {i}")
        try:
            v, x, y = map(float, values[3:] if lid else values[:3])
        except ValueError as e:
            raise ValueError(f"expected a speed, coordinate and signed gauge reading at row {i}") from e
        if not all(map(math.isfinite, (v, x, y))):
            raise ValueError(f"non-finite reading at row {i}")
        rates["deg_s" if lid else "mm_s"].add(v)
        if not 0. <= x <= (115. if lid else 12.) or abs(y) > (60. if lid else 3.):
            raise ValueError(f"outside supported instrument range at row {i}, check units")
        arrays[part, direction].append((x, y))
    if len(ids) != 1 or len(sources) != 1 or any(len(v) > 1 for v in rates.values()):
        raise ValueError("provide one run id, one source and one positive speed per instrument")
    rate = speeds(next(iter(rates["mm_s"]), 10.), next(iter(rates["deg_s"]), 60.))
    parts = sorted({p for (p, d), rows in arrays.items() if rows})
    arrays = {k: v for k, v in arrays.items() if k[0] in parts}
    for key in arrays:
        a = np.asarray(arrays[key])
        lid = key[0] == "lid"
        lo, hi = ANGLE_RANGE if lid else GAP_RANGE
        eps = .11 if lid else .026
        if len(a) < (58 if lid else 40):
            raise ValueError("too few samples on "+str(key))
        x = a[:, 0] if key[1] in ("pull", "open") else a[::-1, 0]
        spacing = np.diff(x)
        max_step = 2.01 if lid else np.where(x[:-1] < .99, .081, .41)
        if (x[0] > lo+eps or x[-1] < hi-eps or (spacing <= 0.).any()
                or (spacing > max_step).any()):
            raise ValueError("ordered, dense, full-range sweep required on "+str(key))
        # Exclude endpoints at a mechanical stop. Do not silently fit a
        # reversal impulse or load applied by a hard stop as magnetic force.
        a = a[(a[:, 0] >= lo-1.e-8) & (a[:, 0] <= hi+1.e-8)]
        if len(a) < 2 or a[:, 0].min() > lo+eps or a[:, 0].max() < hi-eps:
            raise ValueError("insufficient data away from hard stops on "+str(key))
        arrays[key] = a
    info = dict(run=next(iter(ids)), source=next(iter(sources)), rates=rate, parts=parts,
                raw_sha256=hashlib.sha256(raw).hexdigest(),
                samples_sha256={p: checksum([arrays[key].tolist() for key in arrays if key[0] == p])
                                for p in parts})
    return arrays, info


def ordered(a):
    return a if a[0, 0] < a[-1, 0] else a[::-1]


def basis(x, knots):
    """Piecewise-linear interpolation matrix at the actual sample points."""
    i = np.clip(np.searchsorted(knots, x)-1, 0, len(knots)-2)
    t = (x-knots[i])/(knots[i+1]-knots[i])
    matrix = np.zeros((len(x), len(knots)))
    matrix[np.arange(len(x)), i] = 1.-t
    matrix[np.arange(len(x)), i+1] = t
    return matrix


def weights(x):
    """Quadrature weights prevent dense dwell regions dominating the fit."""
    d = np.abs(np.diff(x))
    return np.r_[d[0], d[:-1]+d[1:], d[-1]]/(2.*d.sum())


def identify(initial, experiment, simulation, meta):
    """Fit the conservative table and dissipative branch jointly.

    At the gauge samples subtract simulated gravity, contact, existing
    viscous drag and inertia of the passive coordinates. Fit ONLY the
    residual. A monotone pull is represented as nonnegative drops between
    adjacent knots. No independent real-world claim follows from the fit.
    """
    from scipy.optimize import lsq_linear
    cfg = profile(initial)
    info = {}
    for part in meta["parts"]:
        tab = cfg[part]
        lid = part == "lid"
        xkey, ykey, losskey = (("angle_deg", "torque_mNm", "loss_mNm") if lid else
                               ("gap_mm", "pull_N", "loss_N"))
        knots = np.asarray(tab[xkey])
        n = len(knots) if lid else len(knots)-1
        scale = (math.tanh(math.radians(meta["rates"]["deg_s"])/EPS_W) if lid else
                 math.tanh(meta["rates"]["mm_s"]*.001/EPS_V))
        matrices, targets = [], []
        for key in (k for k in BRANCHES if k[0] == part):
            a = ordered(experiment[key])
            predicted = ordered(simulation[key])
            x = a[:, 0]
            w = np.sqrt(weights(x))
            baseline = np.interp(x, predicted[:, 0], predicted[:, 2])
            b = basis(x, knots)[:, :n]
            direction = 1. if key[1] in ("open", "pull") else -1.
            conservative = b if lid else np.cumsum(b, axis=1)
            matrices.append(np.c_[conservative, b*scale*direction]*w[:, None])
            targets.append((a[:, 1]-baseline)*w)
        A, y = np.vstack(matrices), np.concatenate(targets)
        if np.linalg.matrix_rank(A) != 2*n:
            raise ValueError(f"sweeps cannot resolve {part} profile knots")
        lower = np.r_[np.full(n, -12. if lid else 0.), np.zeros(n)]
        upper = np.r_[np.full(n, 35. if lid else 1.8), np.full(n, 1.4 if lid else .12)]
        sol = lsq_linear(A, y, (lower, upper), method="bvls", tol=1.e-12)
        if not sol.success or not np.isfinite(sol.x).all():
            raise ValueError("residual fit failed for "+part)
        elastic, loss = sol.x[:n], sol.x[n:]
        if not lid:
            elastic = np.r_[np.cumsum(elastic[::-1])[::-1], 0.]
            loss = np.r_[loss, 0.]
        tab[ykey], tab[losskey] = elastic.tolist(), loss.tolist()
        info[part] = dict(rank=2*n, parameters=2*n, rms_residual=float(math.sqrt(sol.cost)),
                          active_bounds=int(np.count_nonzero(sol.active_mask)),
                          load_unit="mN m" if lid else "N")
        cfg.setdefault("fits", {})[part] = dict(source=meta["source"],
                                                run_sha=checksum(meta["run"]),
                                                samples_sha=meta["samples_sha256"][part])
    cfg["source"] = ("synthetic-fit" if any(r["source"] == "synthetic"
                                          for r in cfg["fits"].values()) else "fit")
    return profile(cfg), info


def integral(x, y):
    return float(.5*np.dot(y[:-1]+y[1:], np.diff(x)))


def summary(curves):
    result = {}
    for key in BRANCHES:
        a = curves[key]
        x, y = a[:, 0], a[:, 1]
        lid = key[0] == "lid"
        result["/".join(key)] = dict(
            samples=len(a), units=["deg", "mN m"] if lid else ["mm", "N"],
            min_load=float(y.min()), max_load=float(y.max()),
            work_mJ=integral(np.deg2rad(x) if lid else x, y))
    return result


def compare(measured, predicted):
    """Errors at instrument locations with coordinate-weighted means."""
    result = {}
    for key in measured:
        lid = key[0] == "lid"
        a = measured[key]
        x, y = a[:, 0], a[:, 1]
        curve = ordered(predicted[key])
        z = np.interp(x, curve[:, 0], curve[:, 1])
        w = weights(x)
        err = z-y
        result["/".join(key)] = dict(
            unit="mN m" if lid else "N", samples=len(a),
            mae=float(w@np.abs(err)), rmse=float(math.sqrt(w@err**2)),
            peak_error=float(z.max()-y.max()), max_error=float(np.abs(err).max()),
            work_error_mJ=integral(np.deg2rad(x) if lid else x, err))
    return result


def ensure_separate(cfg, checks, fitting=None):
    """Reject reuse of a run or a relabelled branch pair after a profile reload."""
    a = checks["samples_sha256"]
    ids = {record["run_sha"] for record in cfg.get("fits", {}).values()}
    data = {k: {record["samples_sha"]} for k, record in cfg.get("fits", {}).items()}
    if fitting is not None:
        ids.add(checksum(fitting["run"]))
        for k, sha in fitting["samples_sha256"].items():
            data.setdefault(k, set()).add(sha)
    if checksum(checks["run"]) in ids or any(v in data.get(k, set()) for k, v in a.items()):
        raise ValueError("validation requires a different run and independent data")


def run(directory, *, initial=None, fit=None, validate=None, mm_s=10., deg_s=60.):
    """Create a self-contained result. Input paths are never published."""
    from .buds_chart import plot

    dest = Path(directory).resolve()
    if dest.exists():
        raise FileExistsError(f"choose a fresh directory: {dest}")
    cfg = profile(initial)
    rates = speeds(mm_s, deg_s)
    report = dict(schema="milli.ap2.usbc.gauge.v1", simulator="mujoco-"+mj.__version__,
                  fixture_hz=round(1./DT), inputs=[], initial_sha256=checksum(cfg),
                  scope="Scripted instrument fixture. No proof of tactile equivalence.",
                  sign="Positive extraction / opening. Includes gravity.",
                  unobserved="Hard stops, off-axis loads, pressure distribution and rate dependence.")
    learning, checking = None, None
    if fit is not None:
        learning, meta = read_csv(fit)
        report["inputs"].append(dict(use="fit", **meta))
    if validate is not None:
        checking, held = read_csv(validate)
        ensure_separate(cfg, held, meta if learning is not None else None)
        report["inputs"].append(dict(use="validation", **held))
    if learning is not None:
        before = sweep(cfg, **meta["rates"])
        cfg, report["solver"] = identify(cfg, learning, before, meta)
        report["training_before"] = compare(learning, before)
    # The default output speed is independent of a supplied recording.
    # Compare each recording at its own velocity, never across speeds.
    cache = {}

    def simulate(r):
        k = tuple(sorted(r.items()))
        if k not in cache:
            cache[k] = sweep(cfg, **r)
        return cache[k]

    simulated = simulate(rates)
    report.update(profile_sha256=checksum(cfg), profile_source=cfg["source"],
                  has_instrument_input=any(m["source"] == "instrument" for m in report["inputs"]),
                  simulated=summary(simulated), rates=rates,
                  fitted_parts=sorted(cfg.get("fits", {})))
    if learning is not None:
        report["training_after"] = compare(learning, simulate(meta["rates"]))
    if checking is not None:
        report["validation"] = compare(checking, simulate(held["rates"]))
    dest.mkdir(parents=True)
    write_csv(dest/"template.csv", None, rates, "replace-me", "instrument")
    write_csv(dest/"simulated.csv", simulated, rates)
    for name, obj in (("profile", cfg), ("report", report)):
        with (dest/(name+".json")).open("x", encoding="utf-8") as f:
            json.dump(obj, f, indent=2, allow_nan=False)
            f.write("\n")
    plot(dest/"simulation.svg", simulated, rates, cfg["source"])
    for purpose, readings, details in (
            ("fit", learning, meta if learning is not None else None),
            ("validation", checking, held if checking is not None else None)):
        if readings is not None:
            pred = simulate(details["rates"])
            plot(dest/(purpose+".svg"), pred, details["rates"], cfg["source"],
                 readings, purpose, details["source"])
            write_csv(dest/(purpose+"-prediction.csv"), pred, details["rates"], purpose+"-prediction")
    return dict(directory=str(dest), source=cfg["source"], profile_sha256=checksum(cfg),
                has_instrument_input=report["has_instrument_input"],
                validation=report.get("validation"), scope=report["scope"])
