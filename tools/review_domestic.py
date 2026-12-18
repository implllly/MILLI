"""Offline proof images for household prototypes. Never used in evaluation.

    milli python tools/review_domestic.py out --tasks yellow-leaf=4 door-key=0
    milli python tools/review_domestic.py box.mp4 --lockbox-trace run/trace.npz

Mounted views use the reset camera poses. Scene, detail and extra are inspection
angles. The gallery may use a different robot from the engineering demonstration.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

import milli_sim


def inspection_camera(env, center, offset, f=55.0, stop=21.0):
    """Try neighbouring camera positions if the resting wrist obscures the view."""
    import mujoco as mj
    from milli_living.replay import review_pose
    from milli_living.roster import yaw

    target = np.array(center) * 0.001
    delta = np.array(offset) * 0.001
    length = np.linalg.norm(delta)
    directions = np.array(
        [
            [a * 18.0 / f, b * 13.5 / f, -1.0]
            for a in np.linspace(-0.91, 0.91, 9)
            for b in np.linspace(-0.92, 0.92, 7)
        ]
    )
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    weights = np.exp(-7.0 * np.sum(directions[:, :2] ** 2, axis=1))
    count = len(directions)
    group = np.array([0, 0, 1, 0, 0, 0], np.uint8)
    ids = np.empty(count, np.int32)
    dist = np.empty(count)
    best = None
    price = float("inf")
    for turn in (
        0.0,
        0.29,
        -0.29,
        0.59,
        -0.59,
        0.95,
        -0.95,
        1.29,
        -1.29,
        1.78,
        -1.78,
        2.4,
        -2.4,
        3.14,
    ):
        eye = target + yaw(turn) @ delta
        if eye[0] > 0.836 or abs(eye[1]) > 0.793:
            continue
        cam = review_pose(eye, target, f)
        cam["fstop"] = stop
        rays = (directions @ np.array(cam["R"]).T).ravel()
        mj.mj_multiRay(env.m, env.d, eye, rays, group, True, -1, ids, dist, None, count, length)
        cost = weights @ (dist >= 0.0) + 0.74 * abs(turn)
        if cost < price:
            best, price = cam, cost
        if price == 0.0:
            break
    if best is None:
        raise ValueError(f"No clear camera position for {env.task.task}")
    return best


def shoot(name, seed, folder, width, samples, threads, views, arm):
    start = time.time()
    dst = folder / name
    dst.mkdir(exist_ok=False, parents=True)
    print("rendering", name, seed, width, samples, file=sys.stderr, flush=True)
    with milli_sim.environment("life/" + name, arm=arm, observation="proprio") as (_, e):
        e.reset(seed=seed)
        from engine.milli_robots.signals import plain
        from milli_living.render import Renderer

        vis = Renderer(e.m, arm, e.scene, width, samples, threads, film=True)

        def p(body, of=(0, 0, 0)):
            return e.d.body(body).xpos.copy() * 1000.0 + R(body) @ np.array(of)

        def R(b):
            return e.d.body(b).xmat.reshape(3, 3)

        def frame(center, offset, f=55.0, stop=21.0):
            return inspection_camera(e, center, offset, f, stop)

        try:
            cameras = {k: v.sample(e.d) for k, v in e.rig.cameras.items()}
            sensors = tuple(cameras)
            if name == "door-key":
                from milli_living.replay import review_pose

                a = p("carcase", (0.0, 0.0, 242.0))
                b = p("key", (0.0, 32.0, 0.0))
                # Wide, low view between the resting wrists. A side view of
                # the cabinet would minimise robot pixels but hide the lock.
                eye = a + R("carcase") @ [49.4, 410.1, 95.4]
                cameras["scene"] = review_pose(eye * 0.001, a * 0.001, 15.2)
                cameras["scene"]["fstop"] = 20.0
                cameras["detail"] = frame(
                    p("escutcheon"), R("escutcheon") @ [39.0, 124.0, 32.0], 68.0, 25.0
                )
                cameras["extra"] = frame(b, R("key") @ [-46.0, 61.0, 76.0], 49.0, 32.0)
            elif name in ("laptop-power", "laptop-usbc"):
                pc = p("notebook", (126.0, 58.0, 49.0))
                plug = p("lead", (-7.0, 0.0, 0.0))
                cameras["scene"] = frame(
                    pc * 0.67 + plug * 0.33, R("notebook") @ [-471, 352, 348], 40.0, 16.0
                )
                cameras["detail"] = frame(
                    p("notebook", (0.0, 26.0, 2.0)),
                    R("notebook") @ [-164.0, -51.0, 58.0],
                    59.0,
                    25.0,
                )
                cameras["extra"] = frame(plug, R("lead") @ [48.0, 35.0, 46.0], 58.0, 57.0)
            elif name == "lockbox":
                a = p("box", (0, 0, 38))
                b = p("bow", (0, 34, 0))
                point = 0.66 * a + 0.34 * b
                cameras["scene"] = frame(point, R("box") @ [-177.0, 346.0, 246.0], 42.0, 17.0)
                cameras["detail"] = frame(
                    p("box", (0, 42, 44)), R("box") @ [-57.0, 159.0, 67.0], 63.0, 28.0
                )
                cameras["extra"] = frame(b, [-79.0, -77.0, 95.0], 59.0, 38.0)
            elif name == "ear-tip":
                a = p("earpiece", (0, 0, 7))
                b = p("sleeve", (0, 0, 4))
                span = max(123.0, np.linalg.norm(a - b) + 50.0)
                cameras["scene"] = frame(
                    (a + b) / 2, np.array([-0.54, -0.71, 1.12]) * span, 43.0, 36.0
                )
                cameras["detail"] = frame(
                    p("earpiece", (0.0, -1.0, 13.0)),
                    R("earpiece") @ [-31.0, -53.0, 69.0],
                    59.0,
                    62.0,
                )
                cameras["extra"] = frame(b, [-22.0, -30.0, 33.0], 52.0, 82.0)
            elif name == "zip-bag":
                a = p("pouch")
                facing = R("pouch")
                cameras["scene"] = frame(a, facing @ [-78.0, -156.0, 273.0], 43.0, 18.0)
                cameras["detail"] = frame(p("seam/8"), facing @ [-91.0, 88.0, 48.0], 64.0, 52.0)
                cameras["extra"] = frame(p("seam/1"), facing @ [33.0, 48.0, 16.0], 67.0, 74.0)
            elif name == "remote":
                b = p("aa1")
                c = p("aa2")
                x = np.array([p("pack", (i, 0, 8)) for i in (-44.0, 131.0)] + [b, c])
                center = (x.min(0) + x.max(0)) * 0.5
                span = max(np.ptp(x, axis=0)) * 1.23 + 72.0
                cameras["scene"] = frame(center, np.array([-0.67, 0.49, 1.26]) * span, 42.0, 19.0)
                cameras["detail"] = frame(
                    p("pack", (0, 0, 8)), R("pack") @ [-57.0, -98.0, 130.0], 65.0, 32.0
                )
                cameras["extra"] = frame(c, R("aa2") @ [71.0, 96.0, 101.0], 65.0, 45.0)
            elif name == "bottle":
                a = p("bottle", (0.0, 0.0, -106.0))
                b = p("cap")
                cameras["scene"] = frame(
                    a * 0.66 + b * 0.34 + [0, 0, 20], [-327.0, -219.0, 265.0], 41.0, 16.0
                )
                cameras["detail"] = frame(a + [0.0, 0.0, 99.0], [-64.0, -67.0, 61.0], 62.0, 33.0)
                cameras["extra"] = frame(b, [-71.0, -62.0, 49.0], 60.0, 37.0)
            elif name == "keycap":
                a = p("keyboard", (0, 0, 14))
                b = p("keycap")
                cameras["scene"] = frame(
                    a * 0.69 + b * 0.31, R("keyboard") @ [46.0, -349.0, 340.0], 39.0, 23.0
                )
                cameras["detail"] = frame(
                    p("switch"), R("keyboard") @ [23.0, -35.0, 89.0], 64.0, 42.0
                )
                cameras["extra"] = frame(b + [0, 0, 4], [-35.0, -35.0, 41.0], 57.0, 74.0)
            elif name in ("refill", "change-refill"):
                a = p("barrel")
                b = p("cartridge")
                c = np.array(
                    [p(k, (i, 0, 0)) for k in ("barrel", "cartridge") for i in (-66.0, 66.0)]
                )
                span = max(211.0, np.linalg.norm(np.ptp(c, axis=0)) * 1.12)
                cameras["scene"] = frame(
                    (a + b) / 2, np.array([-0.47, -0.5, 1.27]) * span, 42.0, 28.0
                )
                cameras["detail"] = frame(
                    p("barrel", (39.0, 0.0, 0.0)), R("barrel") @ [52.0, -28.0, 37.0], 68.0, 48.0
                )
                cameras["extra"] = frame(
                    p("cartridge", (62.0, 0.0, 0.0)),
                    R("cartridge") @ [29.0, -31.0, 33.0],
                    61.0,
                    64.0,
                )
            elif name == "shirt-button":
                b = p("facing")
                cameras["scene"] = frame(
                    p("shirt", (0, 17, 5)), R("shirt") @ [77.0, -246.0, 556.0], 35.0, 22.0
                )
                cameras["detail"] = frame(p("button"), R("band") @ [-41.0, -52.0, 72.0], 59.0, 43.0)
                cameras["extra"] = frame(b, R("facing") @ [17.0, -18.0, 54.0], 59.0, 63.0)
                if e.scene.draped:
                    cameras["detail"] = frame(
                        p("shirt", (0, 98, 12)), R("shirt") @ [50.0, -253.0, 246.0], 48.0, 33.0
                    )
            elif name == "yellow-leaf":
                a = p("sapling/soil", (0.0, 0.0, 147.0))
                from milli_living.canopy import surfaces

                sheet = surfaces(e.scene.side, e.scene.pattern)[0][2]
                b = p("leaf0/blade", sheet[10, 6])
                x = R("leaf0/blade") @ (sheet[15, 6] - sheet[6, 6])
                y = R("leaf0/blade") @ (sheet[10, 10] - sheet[10, 2])
                n = np.cross(x, y)
                n /= np.linalg.norm(n)
                cameras["scene"] = frame(a, [-386.0, -122.0, 695.0], 37.0, 17.0)
                cameras["detail"] = frame(b, 231.0 * n + 32.0 * x / np.linalg.norm(x), 47.0, 28.0)
                cameras["extra"] = frame(a, [427.0, 362.0, 460.0], 39.0, 18.0)
            selected = views or [*sensors, "scene", "detail", "extra"]
            if not set(selected) <= set(cameras):
                raise ValueError(f"unknown view, choose from {list(cameras)}")
            record = dict(
                task=name,
                seed=seed,
                arm=arm,
                width=width,
                samples=samples,
                initial=e.report(),
                placement=e.scene.layout,
                cameras={k: cameras[k] for k in selected},
                mounted=list(sensors),
                model_sha=e.manifest["model_sha"],
                offline=True,
            )
            for key in selected:
                pic = vis.frame(e.d, cameras[key])
                Image.fromarray(pic).save(dst / (key + ".png"))
                print(name, key, round(time.time() - start, 2), file=sys.stderr, flush=True)
            (dst / "capture.json").write_text(
                json.dumps(plain(record), ensure_ascii=False, allow_nan=False, indent=2) + "\n",
                encoding="utf8",
            )
        finally:
            vis.close()


def box_movie(dest, trace, width, samples, threads, fps):
    """One straight cut across the wrist sweep in the documented AC example."""
    import mujoco as mj
    from milli_living.replay import movie, play, review_pose
    from milli_living.roster import yaw

    if dest.suffix.lower() != ".mp4" or dest.exists() or not 1 <= fps <= 50 or width % 8:
        raise ValueError("choose a new MP4, 1–50 fps and a multiple of eight for width")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with play(trace, "review", width, samples, threads) as player:
        data = player.trace
        if (str(data["task"]), str(data["robot"]), int(data["seed"]), int(data["hz"])) != (
            "life/lockbox",
            "ac",
            3,
            50,
        ):
            raise ValueError("the two angles cover the AC lockbox example at seed 3")
        d = player.data
        d.qpos[:] = data["qpos"][0]
        mj.mj_forward(player.m, d)
        b = d.body("box")
        a = np.arctan2(*b.xmat.reshape(3, 3)[:2, 0][::-1]) + np.pi / 2
        bow = d.body("bow")
        key = bow.xpos + bow.xmat.reshape(3, 3) @ [0.0, 0.034, 0.0]
        center = 0.78 * b.xpos + 0.22 * key + [0.0, 0.0, 0.046]
        cameras = []
        for deg, turn, span in ((27.0, -0.37, 0.346), (24.0, 0.69, 0.336)):
            v = np.deg2rad(deg)
            eye = center + span * 58.0 / 36.0 * (yaw(a + turn) @ [np.cos(v), 0.0, np.sin(v)])
            cam = review_pose(eye, center, 58.0)
            cam["fstop"] = 25.0
            cameras.append(cam)
        t = data["time"]
        ids = np.rint(np.linspace(0, len(t) - 1, 1 + round(t[-1] * fps))).astype(int)
        with movie(dest, width, fps) as append:
            for i, k in enumerate(ids):
                player.fixed = cameras[int(k >= 384)]
                append(player.frame(k))
                if i % 10 == 0 or i == len(ids) - 1:
                    print(f"Rendered {i + 1}/{len(ids)}", file=sys.stderr, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    choices = parser.add_mutually_exclusive_group()
    choices.add_argument("--tasks", nargs="+", metavar="NAME[=SEED]")
    choices.add_argument(
        "--lockbox-trace", type=Path, help="Two angles of the documented lockbox example"
    )
    parser.add_argument("--width", type=int, default=1024)
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--threads", type=int, default=6)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--arm", default="ac")
    parser.add_argument("--views", nargs="+", help="Mounted camera names, scene, detail or extra")
    args = parser.parse_args()
    dest = args.output.resolve()
    if args.lockbox_trace:
        if args.views or args.arm != "ac":
            parser.error("lockbox movie uses the two fixed AC example angles")
        trace = args.lockbox_trace.resolve(strict=True)
        with milli_sim.session():
            box_movie(dest, trace, args.width, args.samples, args.threads, args.fps)
        return
    with milli_sim.session():
        from milli_living.expansion import catalog

        tasks = catalog()["tasks"]
    jobs = {}
    for item in args.tasks or tasks.keys():
        k, sep, s = item.partition("=")
        name = k.removeprefix("life/")
        if "life/" + name not in tasks or name in jobs:
            parser.error(f"choose distinct tasks from {list(tasks)}")
        if sep and (not s.isdecimal() or int(s) >= 2**32):
            parser.error("seeds must be unsigned 32-bit integers")
        jobs[name] = int(s) if sep else tasks["life/" + name]["example_seed"]
        if (dest / name).exists():
            parser.error(f"choose a fresh destination for {name}")
    for name, seed in jobs.items():
        shoot(name, seed, dest, args.width, args.samples, args.threads, args.views, args.arm)


if __name__ == "__main__":
    main()
