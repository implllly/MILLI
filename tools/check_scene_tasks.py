"""Run the scheduled native cases and/or all task/robot pairs through the scene API."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import gc
from pathlib import Path
import traceback

import numpy as np

from milli_sim import Scene, open_task, session

ROOT = Path(__file__).resolve().parents[1]


def compare_template(layout, native):
    # The first registered task supplies each editable AC-One reference mount.
    # Extra static frame bodies and namespace prefixes change numeric IDs.
    model, data = layout.compile()
    ref = native.model
    for attr in ("ngeom", "njnt", "nq", "nv", "nu", "ncam", "nsite", "ntendon",
                 "npair", "nexclude", "neq", "nsensor"):
        assert getattr(model, attr) == getattr(ref, attr), attr
    for attr in ("timestep", "integrator", "solver", "cone", "iterations", "impratio",
                 "tolerance", "ccd_iterations", "ccd_tolerance", "disableflags", "enableflags"):
        assert getattr(model.opt, attr) == getattr(ref.opt, attr), attr
    for attr in ("jnt_type", "jnt_range", "dof_damping", "actuator_trnid",
                 "actuator_gainprm", "actuator_biasprm", "cam_fovy"):
        np.testing.assert_allclose(getattr(model, attr), getattr(ref, attr), atol=1e-13, err_msg=attr)
    np.testing.assert_allclose(data.ctrl, native.data.ctrl, atol=1e-12)
    if layout.tasks[0].startswith(("seal", "bearing", "rj45")):
        np.testing.assert_allclose(data.qpos, native.data.qpos, atol=1e-10)


def check(job):
    layout, identifier, robot = job
    try:
        if layout is None:
            context = open_task(case_key=identifier, horizon=1)
        else:
            template = Scene.load(layout)
            context = template.open_task(identifier, robot=robot, horizon=1)
        with context as scene:
            from precisionbench.catalog import hold
            before, _ = scene.reset(seed=scene.case.seed if layout is None else 17)
            model, data = scene.model, scene.data
            if layout is not None and robot == "ac" and identifier == template.tasks[0]:
                compare_template(template, scene)
            start = data.time
            assert model.nu and model.ncam and data.model is model
            after, reward, terminated, truncated, _ = scene.step(hold(before))
            assert data.time > start and np.isfinite(reward)
            assert np.isfinite(data.qpos).all() and not data.warning.number.any()
            assert np.isfinite(after["q"]).all() and (terminated or truncated)
            assert "strict" in scene.report()
            if layout is not None:
                port = scene.interface()
                assert (port.task_id, port.robot) == (identifier, robot)
    except Exception:
        return traceback.format_exc()
    finally:
        gc.collect()


def jobs(group):
    if group != "pairs":
        with session() as workcell:
            keys = list(workcell.schedule())
        for key in keys:
            yield None, key, None
    if group != "cases":
        from milli_eval.protocol_v2 import catalog
        tasks = catalog()
        layouts = {}
        for path in (ROOT / "scenes").glob("*/*.json"):
            for task in Scene.load(path).tasks:
                assert task not in layouts
                layouts[task] = path
        assert layouts.keys() == tasks.keys(), layouts.keys() ^ tasks.keys()
        for task, row in tasks.items():
            for robot in row["robots"]:
                yield layouts[task], task, robot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--group", choices=("pairs", "cases", "all"), default="all")
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    work = list(jobs(args.group))
    errors = 0
    with ProcessPoolExecutor(args.workers) as pool:
        for index, (job, error) in enumerate(zip(work, pool.map(check, work)), 1):
            errors += bool(error)
            print(index, len(work), job[1], job[2] or "", error or "passed", flush=True)
    print(len(work) - errors, "passed,", errors, "failed")
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
