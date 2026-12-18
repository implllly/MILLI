"""Contact-driven cabinet and chest tests without a robot or a hidden latch.

Initial pose: the key is already in hand, aligned with the entrance, in the
air by design. A compliant *external wrench on the key alone* models a test
driver, not an autonomous pick. No coordinate is overwritten after the
initial pose is set. Pull tests use the same hinge torque with and without
the key. These are geometric engineering assumptions, not hardware ratings.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

import milli_sim


def ease(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


def trial(m, mj, kind, turn, seat, target=40.0):
    d = mj.MjData(m)
    dt = m.opt.timestep
    cab = kind == "cabinet"
    lid = "lock" if cab else "lid"
    hinge = m.joint("joint/" + lid)
    rotjoint = d.joint("joint/rotor")
    key = d.joint("free/key")
    adr = m.joint("free/key").dofadr.item()
    b = m.body("key").id
    frame = m.body("lock").id
    torque = 0.11 if cab else 0.30
    mj.mj_step(m, d, nstep=round(0.24 / dt))
    mj.mj_forward(m, d)
    gap = 0.007
    if turn:
        key.qpos[:3] = d.xpos[frame] - d.xmat[frame].reshape(3, 3)[:, 0] * gap
        key.qpos[3:] = d.xquat[frame]
        key.qvel[:] = 0
        d.qacc_warmstart[:] = 0
        mj.mj_forward(m, d)
    prev = key.qpos[:3].copy()
    pulltime = 2.32 if turn else 0.10
    samples = []
    maxerr = 0.0
    maxpenetration = 0.0
    maxfinger = 0.0
    peaktorque = 0.0
    contact_pair = None
    witness = set()
    last = 0.0
    nsteps = round((pulltime + (1.55 if target > 40.0 else 0.82)) / dt)
    for i in range(nsteps + 1):
        t = i * dt
        if turn:
            # Build the moving target in the *housing* frame, never from the
            # internal rotor. Only fingertip loads rotate the unattached key.
            distance = -gap + (seat + gap) * ease((t - 0.045) / 0.617)
            u = min(1.0, max(0.0, (t - 0.90) / 1.25))
            # The controller winds up slightly against the dry friction.
            angle = 97.0 * ease(u) - 4.3 * ease((t - 2.16) / 0.13)
            R = d.xmat[frame].reshape(3, 3)
            K = d.xmat[b].reshape(3, 3)
            rel = R.T @ K
            turnerr = Rotation.from_matrix(
                rel.T @ Rotation.from_euler("x", angle, degrees=True).as_matrix()
            ).as_rotvec()
            goal = d.xpos[frame] + R[:, 0] * distance
            diff = goal - key.qpos[:3]
            speed = (goal - prev) / dt
            prev = goal.copy()
            vel = key.qvel
            rate = np.deg2rad(97.0) * 6 * u * (1 - u) / 1.25
            force = diff * 2400.0 + (speed - vel[:3]) * 6.7
            moment = np.clip(
                turnerr * [0.392, 0.328, 0.328]
                + ([rate, 0.0, 0.0] - vel[3:]) * [0.000319, 0.0011, 0.0011],
                -0.054,
                0.054,
            )
            d.qfrc_applied[adr : adr + 3] = force + d.qfrc_bias[adr : adr + 3]
            d.qfrc_applied[adr + 3 : adr + 6] = moment + d.qfrc_bias[adr + 3 : adr + 6]
            maxerr = max(maxerr, np.linalg.norm(diff) * 1000.0)
            maxfinger = max(maxfinger, np.linalg.norm(d.qfrc_applied[adr : adr + 3]))
            peaktorque = max(peaktorque, abs(moment[0]))
        # Ramp the opening moment over 100 ms in *both* trials. A
        # discontinuous torque step excites an unrealistic impact on the catch.
        d.qfrc_applied[hinge.dofadr[0]] = torque * ease((t - pulltime) / 0.10)
        if d.ncon:
            idx = int(np.argmin(d.contact.dist))
            if -1.0e3 * d.contact.dist[idx] > maxpenetration:
                maxpenetration = float(-1.0e3 * d.contact.dist[idx])
                contact_pair = [m.geom(int(g)).name for g in d.contact[idx].geom]
            for c in d.contact:
                u1, u2 = (m.geom_bodyid[g] for g in c.geom)
                if u1 == 0 or u2 == 0:
                    continue
                witness.add(tuple(sorted([m.body(u1).name, m.body(u2).name])))
        opening = float(np.rad2deg(d.qpos[hinge.qposadr[0]]))
        done = opening >= target or i == nsteps
        if t + dt * 0.5 >= last or done:
            samples.append(
                dict(
                    t=t,
                    qpos=d.qpos.tolist(),
                    rotor=float(np.rad2deg(rotjoint.qpos[0])),
                    open_deg=opening,
                    slide_mm=float(-d.joint("joint/bolt").qpos[0] * 1.0e3) if cab else None,
                    key_deg=float(np.rad2deg(np.arctan2(rel[2, 1], rel[1, 1]))) if turn else None,
                    insertion_mm=float((R[:, 0] @ (key.qpos[:3] - d.xpos[frame])) * 1.0e3)
                    if turn
                    else None,
                )
            )
            last += 1.0 / 48.0
        if done:
            break
        mj.mj_step(m, d)
    report = dict(
        external_key_driver=turn,
        step_s=dt,
        hinge_moment_Nm=torque,
        ramp_s=0.1,
        pull_started_s=pulltime,
        final_open_deg=opening,
        final_rotor_deg=samples[-1]["rotor"],
        max_depth_mm=maxpenetration,
        deepest_pair=contact_pair,
        max_key_error_mm=maxerr,
        peak_key_force_N=maxfinger,
        peak_drive_Nm=peaktorque,
        contacts=sorted(witness),
        warnings=[i for i, z in enumerate(d.warning) if z.number],
        trace=samples,
    )
    stop = tuple(sorted(["bolt", "cabinet"] if cab else ["lid", "rotor"]))
    report["valid"] = bool(
        not report["warnings"]
        and np.isfinite(d.qpos).all()
        and maxpenetration < 0.03
        and (
            (
                opening >= target - 0.05
                and 86.0 < report["final_rotor_deg"] < 91.0
                and ("key", "rotor") in witness
                and maxerr < 0.18
            )
            if turn
            else (opening < 0.8 and stop in witness)
        )
    )
    return report


def main(caller):
    import mujoco as mj
    from milli_living.product_lab import kit_for

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("models", nargs="+", choices=["cabinet", "chest"])
    parser.add_argument(
        "--target",
        type=float,
        default=40.0,
        help="Terminate at this hinge angle in degrees (40 to 78)",
    )
    cfg = parser.parse_args()
    if not 40.0 <= cfg.target <= 78.0:
        parser.error("Target outside the tested hinge interval")
    if cfg.folder is not None:
        cfg.folder = (caller / cfg.folder).resolve()
    ok = True
    for case in cfg.models:
        folder = cfg.folder / case
        m = mj.MjModel.from_xml_path(str(folder / "table.xml"))
        # Twice the rate used for ordinary gravity-only releases, for the
        # key's low rotational inertia during the contact-driven trial.
        m.opt.timestep = 0.00025
        seat = (kit_for(case).dims["shoulder"] - 0.07) * 0.001
        report = dict(
            model=case,
            version=mj.__version__,
            role="aligned key load test",
            target_deg=cfg.target,
            trials=[],
        )
        for phase in [False, True]:
            r = trial(m, mj, case, phase, seat, cfg.target)
            report["trials"].append(r)
            print(case, phase, {k: v for k, v in r.items() if k != "trace"}, flush=True)
            ok = ok and r["valid"]
        (folder / "turn.json").write_text(
            json.dumps(report, indent=1, allow_nan=False), encoding="utf-8"
        )
    if not ok:
        raise SystemExit("Mechanical turn trial failed")


if __name__ == "__main__":
    caller = Path.cwd()
    with milli_sim.session():
        main(caller)
