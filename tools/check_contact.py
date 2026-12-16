"""Deterministic tests for the AirPods Pro 2 instrument and task integration.

Run with ./milli python tools/check_contact.py. No robot or measured data.
"""
import copy
import csv
import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

import milli_sim


def reject(fn, exc=ValueError):
    try:
        fn()
    except exc:
        return
    raise AssertionError("invalid input accepted")


def passive():
    from milli_living.buds_load import Well, hinge, profile
    from milli_living.buds_bench import fixture
    import mujoco as mj
    cfg = profile()
    m, p = fixture(cfg)
    assert abs(m.body_subtreemass[p.case]-.0508) < 1.e-9
    for body, side in zip(p.buds, "LR", strict=True):
        assert abs(m.body_subtreemass[body]-.0053) < 1.e-9
        w = Well(cfg, side)
        for delta in ([0., 0., .4], [1.6, -1.7, 2.1], [.1, .3, -1.6],
                      [1., 1., -2.4], [5., 3., 14.]):
            f = w.at(delta, 0.)[0]
            grad = np.array([(w.at(delta+r, 0.)[3]-w.at(delta-r, 0.)[3])/2.e-6
                             for r in np.eye(3)*1.e-6])
            np.testing.assert_allclose(f, -grad, atol=1.e-7)
        assert np.linalg.norm(w.at([0., 0., 12.], -.3)[0]) == 0.
        assert w.at([0., 0., 0.], 0.)[1] > w.at([0., 0., 4.], 0.)[1] > 0.
    assert hinge(cfg, 0., 0.)[0] < 0. < hinge(cfg, np.deg2rad(115.), 0.)[0]
    for v in (-.4, .4):
        assert hinge(cfg, 1.4, v)[1]*v < 0.
    d = mj.MjData(m)
    d.joint("lid/hinge").qpos[0] = np.deg2rad(110.)
    for k in "LR":
        d.joint(k+"/gauge").qpos[0] = .002
    d.qfrc_applied[:] = 1.e-7
    applied = d.qfrc_applied.copy()
    p.step(m, d, 400)
    assert np.array_equal(applied, d.qfrc_applied)
    assert min(p.band_N.ravel()) > .005 and max(d.joint(k+"/gauge").qpos[0] for k in "LR") < .00024
    assert p.envelope()["valid"]
    p.peak[23] = 154.
    p.step(m, d)
    assert not p.envelope()["valid"] and p.envelope()["exceeded"] == ["grip_N"]
    for name, val in (("tab_mu", float("nan")), ("radius_mm", False), ("dock_N_m", -1.)):
        reject(lambda: profile({**cfg, name: val}))
    bad = copy.deepcopy(cfg)
    bad["L"]["pull_N"][-1] = .01
    reject(lambda: profile(bad))
    bad["L"]["pull_N"][-1] = 0.
    bad["R"]["gap_mm"][1] = 0.
    reject(lambda: profile(bad))


def instrument(t):
    from milli_living.buds_bench import (sweep, profile, speeds, write_csv, read_csv, run)
    truth = profile()
    for side, factor in (("L", .76), ("R", 1.27)):
        tab = truth[side]
        tab["pull_N"] = (np.array(tab["pull_N"])*factor).tolist()
        tab["loss_N"] = (np.array(tab["pull_N"])*.056).tolist()
    for name, factor in (("torque_mNm", 1.24), ("loss_mNm", 2.)):
        tab = truth["lid"]
        tab[name] = (np.array(tab[name])*factor).tolist()
    for name, rates in [("A", speeds(10., 60.)), ("B", speeds(8., 75.))]:
        data = sweep(truth, **rates)
        write_csv(t/(name+".csv"), data, rates, "synthetic-"+name)
        assert abs(data["L", "pull"][-1, 1]-.0053*9.81) < 1.e-5
    out = t/"identified"
    info = run(out, fit=t/"A.csv", validate=t/"B.csv")
    assert not info["has_instrument_input"] and info["source"] == "synthetic-fit"
    for branch, metrics in info["validation"].items():
        assert metrics["rmse"] < (.01 if branch.startswith("lid") else .003), branch
    recovered = json.loads((out/"profile.json").read_text())
    for k in ("L", "R", "lid"):
        for name, a in recovered[k].items():
            np.testing.assert_allclose(a, truth[k][name], atol=.003)
    reject(lambda: read_csv(out/"template.csv"))
    reject(lambda: run(out, fit=t/"A.csv"), FileExistsError)
    reject(lambda: run(t/"reject", fit=t/"A.csv", validate=t/"A.csv"))
    raw = (t/"A.csv").read_text()
    (t/"rename.csv").write_text(raw.replace("synthetic-A", "renamed"))
    reject(lambda: run(t/"reject", fit=t/"A.csv", validate=t/"rename.csv"))
    reject(lambda: run(t/"reject", initial=recovered, validate=t/"rename.csv"))
    assert not (t/"reject").exists()
    readings, _ = read_csv(t/"A.csv")
    left = {k: a for k, a in readings.items() if k[0] == "L"}
    write_csv(t/"only-left.csv", left, speeds(10., 60.), "one-bud")
    run(t/"left", fit=t/"only-left.csv")
    partial = json.loads((t/"left/profile.json").read_text())
    assert list(partial["fits"]) == ["L"] and partial["L"] != profile()["L"]
    assert partial["R"] == profile()["R"] and partial["lid"] == profile()["lid"]
    left.pop(("L", "insert"))
    write_csv(t/"unpaired.csv", left, speeds(10., 60.), "missing-half")
    reject(lambda: read_csv(t/"unpaired.csv"))
    with (t/"A.csv").open(newline="") as f:
        rows = list(csv.reader(f))
    for trial, (j, v) in enumerate(((1, "real"), (4, "0"), (5, "12."), (6, "nan"), (8, "2"))):
        item = rows[1].copy()
        item[j] = v
        invalid = t/f"bad{trial}.csv"
        with invalid.open("w", newline="") as f:
            csv.writer(f).writerows([rows[0], item]+rows[2:])
        reject(lambda: read_csv(invalid))
    # A fresh process must resolve all four paths against its caller,
    # including output paths containing spaces. This also exercises the
    # Windows front end's shared Python option parser.
    cli = Path(__file__).resolve().with_name("life.py")
    result = subprocess.run([sys.executable, str(cli), "contact", "relative paths",
                             "--profile", "identified/profile.json", "--fit", "A.csv",
                             "--validate", "B.csv"], cwd=t, stdout=subprocess.PIPE, check=True)
    assert Path(json.loads(result.stdout)["directory"]) == (t/"relative paths").resolve()
    assert (t/"relative paths/validation.svg").is_file()
    return recovered


def task(t, cfg):
    from milli_living import task as case
    from milli_living.reference import example
    from milli_living.replay import read_trace
    from precisionbench.catalog import hold
    reject(lambda: case("life/lens").open(contact_profile=cfg))
    code = []
    for i, config in enumerate((None, cfg)):
        e = case("life/earbuds").open("proprio", hz=50, contact_profile=config)
        try:
            e.prepare(4)
            plan = example(e)
            obs, _ = e.reset(seed=4)
            code.append(e.manifest["model_sha"])
            assert not set(obs).intersection(("charge", "forces", "contact_profile", "qpos"))
            for _ in range(2):
                obs, reward, success, timeout, _ = e.step(hold(obs))
                assert not (reward or success or timeout)
            trace = e.contact_trace()
            assert trace["samples"].shape == (80, 50) and trace["hz"] == 2000
            assert len(set(trace["columns"])) == 50 and e.ticks < len(plan.commands)
            np.testing.assert_allclose(trace["samples"][:, 0], np.arange(80)/2000.)
            dest = t/f"episode{i}.npz"
            e.save_trace(dest)
            assert read_trace(dest)["contact_profile"] == e.physics.cfg
            assert e.physics.cfg["source"] == ("synthetic-fit" if i else "unmeasured-prior")
        finally:
            e.close()
    assert code[0] != code[1]


if __name__ == "__main__":
    with milli_sim.session(), TemporaryDirectory() as d:
        passive()
        print("passive force, units and interlocks OK", flush=True)
        params = instrument(Path(d))
        print("synthetic fit, held-out speed and input rejection OK", flush=True)
        task(Path(d), params)
        print("contact trace, profile and observation isolation OK", flush=True)
