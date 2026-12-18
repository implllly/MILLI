"""Policy evaluation and independent replay on a fresh MILLI layout."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time

import milli_sim
from engine.milli_robots import available
from engine import visual_profile
from runner import milli
from runner.milli import load, require, result, sha, write


def identity(case, layout):
    return dict(key=f"random/{case.number:02}-{case.arm}-{layout['seed']}-{layout['posture']}",
                number=case.number, arm=case.arm, task=case.task, start=case.start)


def evaluate(args):
    from milli_eval.capture import attach, policy_interface, policy_session
    dest = args.directory.resolve()
    if dest.exists():
        raise FileExistsError(f"choose a new output directory: {dest}")
    if args.plugins:
        sys.path.append(str(args.plugins.resolve()))
    if args.agent in ("hold", "route"):
        require(args.frames > 0, "stationary diagnostics require --frames")
    require(args.frames >= 0, "negative frame budget")
    start = time.monotonic()
    with milli_sim.environment(
        args.number, arm=args.arm, observation=args.observation, command=args.action,
        hz=args.hz, language=args.language, maximum_chunk=args.chunk, width=args.width,
        samples=args.samples, stride=args.stride, render_threads=getattr(args, "render_threads", 1),
        horizon=args.frames or None, posture=args.posture, views=args.views, hand=args.hand,
    ) as (case, env):
        from precisionbench import Harness
        from precisionbench.evaluation import factory

        seed = env.prepare(args.seed)
        interface = env.interface()
        candidate = factory(args.agent)(policy_interface(interface, args))
        fn, skills = candidate if isinstance(candidate, tuple) else (candidate, None)
        dest.mkdir(parents=True, exist_ok=False)
        write(dest / "layout.json", env.manifest)
        write(dest / "interface.json", asdict(interface))
        tag = dict(
            runner=milli.VERSION, revision="instruction-1", build=milli.BUILD,
            release=sha(milli.HERE / "inventory.json"), case=identity(case, env.manifest),
            track=env.manifest["sampler"], seed=seed, posture=env.posture,
            layout_sha=sha(dest / "layout.json"), views=args.views,
            hand=args.hand, control_hand=interface.control_hand,
            interface_sha=sha(dest / "interface.json"),
            budget="diagnostic" if args.frames else "full-budget", options=env.settings,
            method=args.agent, label=args.label, capture=args.record,
        )
        visual_profile.record(tag)
        if getattr(args, "on_demand", False):
            from demand import MODE, DemandHarness
            tag["exposure_mode"] = MODE
        write(dest / "launch.json", tag)
        stream = None
        try:
            if args.record:
                from capture import Stream
                stream = Stream(env, dest, interface, tag)
                stream, fn, skills = attach(stream, fn, skills, interface, args)
            if "exposure_mode" in tag:
                h = DemandHarness(env, stream, fn, skills)
            else:
                h = Harness(stream if stream is not None else env, fn, skills=skills)
            with policy_session(fn):
                report = h.run(seed, save=dest / "episode.npz")
            outcome = result(report, h.rewards[-1])
            require(set(h.current.get("images", ())) == set(env.protocol.cameras), "wrong cameras")
            obs = dict(instruction=h.current["instruction"], cameras=list(env.protocol.cameras),
                       n_action=env.action_space.shape[0])
            if stream is not None:
                obs["recording"] = stream.finish(dest, outcome["strict"])
        finally:
            if stream is not None:
                stream.close()
    write(dest / "report.json", report)
    value = dict(**tag, **outcome, **obs, archive=sha(dest / "episode.npz"),
                 elapsed=time.monotonic() - start, launch_sha=sha(dest / "launch.json"))
    write(dest / "result.json", value)
    return value


def plain(value):
    return json.loads(json.dumps(value, allow_nan=False))


def audit(args):
    """Rebuild the draw from its seed, then compare *every* step to the archive."""
    dest = args.directory.resolve()
    launch = load(dest / "launch.json")
    visual_profile.check(launch)
    saved = load(dest / "result.json")
    require(saved["launch_sha"] == sha(dest / "launch.json")
            and all(saved[k] == value for k, value in launch.items()), "launch metadata")
    require(launch["revision"] == "instruction-1" and launch["runner"] == milli.VERSION
            and launch["build"] == milli.BUILD
            and launch["release"] in (milli.PRE_REGISTRY, milli.PRE_EXPORT, milli.PRE_RENDER_THREADS, milli.PRE_DEMAND,
                                      milli.DEMAND_PREVIEW, sha(milli.HERE / "inventory.json")), "release")
    path = dest / "episode.npz"
    require(saved["archive"] == sha(path), "archive integrity")
    require(launch["layout_sha"] == sha(dest / "layout.json"), "layout integrity")
    layout = load(dest / "layout.json")
    seed = launch["seed"]
    with milli_sim.environment(
        launch["case"]["number"], arm=launch["case"]["arm"], posture=launch["posture"],
        views=launch["views"], hand=launch["hand"], **launch["options"],
    ) as (case, env):
        from milli_layouts.sampling import VERSION
        from precisionbench.core import fingerprint
        from precisionbench.evaluation import seconds
        from workcell.evaluation import read

        require(launch["track"] == VERSION, "unknown layout version")
        require(launch["case"] == identity(case, layout), "case")
        require(launch["budget"] in ("diagnostic", "full-budget"), "unknown budget")
        if launch["budget"] == "full-budget":
            require(env.settings["horizon"] == seconds(case) * env.settings["hz"], "budget")
        record, actions, hashes, rewards = read(path)
        require(launch.get("exposure_mode") == record["config"].get("exposure_mode") and
                ("exposure_mode" not in launch or launch["capture"] is True), "exposure mode")
        require(record == load(dest / "report.json") and seed == record["seed"], "report")
        require(len(actions) > 0, "empty action trace")
        require(all(saved[k] == v for k, v in result(record, rewards[-1]).items()), "verdict")
        if launch["capture"]:
            from capture import check_file
            check_file(dest)
        if "exposure_mode" in record["config"]:
            from demand import replay_episode
            env = replay_episode(env, record, path)
        o, _ = env.reset(seed=seed)
        require(layout == plain(env.manifest), "reconstructed layout")
        require(launch['control_hand'] == env.control_hand, 'controlled hand')
        require(sha(dest / "interface.json") == launch["interface_sha"]
                and plain(asdict(env.interface())) == load(dest / "interface.json"),
                "reconstructed interface")
        require(plain(env.specification()) == record["config"], "episode configuration")
        require(fingerprint(o) == hashes[0], "initial observation")
        require(list(env.protocol.cameras) == saved["cameras"], "mounted cameras")
        require(actions.shape[1:] == env.action_space.shape == (saved["n_action"],), "action shape")
        require(len(actions) <= env.protocol.horizon, "episode length")
        for i, action in enumerate(actions, 1):
            require(env.action_space.contains(action), "action bounds")
            o, reward, done, cut, _ = env.step(action)
            require(reward == rewards[i-1] and bool(done or cut) == (i == len(actions)),
                    f"reward or stop at action {i}")
            require(fingerprint(o) == hashes[i], f"observation after action {i}")
        require(o["instruction"] == saved["instruction"], "instruction")
        require(plain(env.report()) == record["metrics"], "mechanical outcome")
    return dict(verified=True, case=launch["case"]["key"], steps=len(actions),
                control_hand=launch["control_hand"], cameras=saved["cameras"],
                strict=saved["strict"], budget=launch["budget"], hash=saved["archive"])


def main():
    parser = argparse.ArgumentParser(prog="milli", description=__doc__)
    sub = parser.add_subparsers(required=True)
    p = sub.add_parser("test", help="evaluate on a fresh or seeded layout")
    p.add_argument("number", type=int, choices=range(1, 34), metavar="N", help="task 1 to 33")
    p.add_argument("directory", type=Path, help="new output directory")
    p.add_argument("--agent", required=True, help="module:factory or a hold diagnostic")
    p.add_argument("--plugins", type=Path, help="directory of trusted policy modules")
    p.add_argument("--arm", choices=available("industrial"), default="ac")
    p.add_argument("--seed", type=int, help="uint32, omit to draw a new seed")
    p.add_argument("--hand", default="auto", choices=("auto", "left", "right"),
                   help="require this control hand on the same draw. Does not select cameras")
    p.add_argument("--posture", choices=("home", "ready", "handoff"),
                   help="default home, except M3 tasks 6 and 7 which require handoff")
    p.add_argument("--views", default="mounted", choices=("mounted", "active"),
                   help="all mounted cameras, or the original task subset for old recordings")
    p.add_argument("--observation", default="rgb_proprio",
                   choices=("rgb", "rgb_proprio", "proprio", "state"))
    p.add_argument("--action", default="joint",
                   choices=("joint", "pose_base", "delta_base", "delta_tool"))
    p.add_argument("--record", action="store_true", help="also save observations.h5")
    p.add_argument("--frames", type=int, default=0, help="short diagnostics only, in action steps")
    p.add_argument("--language", default="zh", choices=("zh", "en"))
    p.add_argument("--label", default="local")
    for name, default in (("hz", 20), ("width", 320), ("samples", 4), ("stride", 1), ("chunk", 12)):
        p.add_argument("--" + name, type=int, default=default)
    from milli_eval.cli import add_media, add_render_threads, single
    add_render_threads(p)
    add_media(p)
    p.set_defaults(run=lambda args: single(args, "random", evaluate))
    p = sub.add_parser("audit")
    p.add_argument("directory", type=Path)
    p.set_defaults(run=audit)
    args = parser.parse_args()
    print(json.dumps(args.run(args), ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
