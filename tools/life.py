"""MILLI Everyday command line. Run through milli / milli.cmd."""
import argparse
from contextlib import ExitStack
from dataclasses import asdict, replace
import json
from pathlib import Path
import sys
import time

import numpy as np

import milli_sim
from engine.milli_robots import available, resolve
from engine.milli_robots.protocol import COMMANDS, OBSERVATIONS
from engine import visual_profile
from runner import milli
from runner.milli import load, require, result, sha, write


def _eligibility(key, platforms):
    # Keep the legacy shape when every listed rig supports the task.
    keys = available("everyday", key)
    return {} if keys == platforms else {"robots": keys}


def catalog(_):
    with milli_sim.session():
        from milli_living import PLATFORMS, TASKS, VERSION
        return dict(version=VERSION,
                    robots={k: resolve(k).cameras for k in PLATFORMS},
                    tasks={k: dict(zh=s.instruction[0], en=s.instruction[1],
                                   seconds=s.seconds, faults=f, **_eligibility(k, PLATFORMS)) for k, (s, _, f) in TASKS.items()})


def expansion(_):
    with milli_sim.session():
        from milli_living import EXPANSION, PLATFORMS, Case
        scenes = {k: Case(k, "").scene for k in EXPANSION}
        return dict(version="everyday-extension-1",
                    robots={k: resolve(k).cameras for k in PLATFORMS},
                    tasks={k: dict(zh=s.instruction[0], en=s.instruction[1], seconds=s.seconds,
                                   **_eligibility(k, PLATFORMS)) for k, s in scenes.items()})


def prototypes(args):
    """Engineering examples with known poses, separate from the policy catalog."""
    with milli_sim.session():
        from milli_living.expansion import catalog as prototype_catalog
        return prototype_catalog(args.seed)


def models(args):
    dest = args.directory.resolve() if args.directory else None
    with milli_sim.session():
        from milli_living.product_index import models as index
        if args.design is None:
            return index()
        if args.design not in index()["designs"]:
            raise ValueError("unknown model, see life models")
        from milli_living.product_table import export_scene
        return export_scene(args.design, dest, args.seed, contents=args.contents)


def key(name):
    return name if name.startswith("life/") else "life/"+name


def evaluate(args):
    from runner.capture import Stream
    from milli_eval.capture import attach, policy_interface, policy_session
    dest = args.directory.resolve()
    if dest.exists():
        raise FileExistsError(f"choose a new output directory: {dest}")
    example = args.operation == "demo"
    if example:
        args.action = "joint"
        args.hz = 50
        args.agent = "privileged-reference"
        args.frames = None
        args.plugins = None
    if args.plugins:
        sys.path.append(str(args.plugins.resolve(strict=True)))
    if args.agent in ("hold", "route"):
        require(args.frames and args.frames > 0, "stationary diagnostics require --frames")
    options = dict(
        observation=args.observation, command=args.action, hz=args.hz, horizon=args.frames or None,
        language=args.language, maximum_chunk=args.chunk, width=args.width,
        samples=args.samples, stride=args.stride, render_threads=args.render_threads)
    if args.contact_profile is not None:
        params = load(args.contact_profile)
        if not isinstance(params, dict):
            raise ValueError("a contact profile must be a JSON object")
        options["contact_profile"] = params
    start = time.monotonic()
    with milli_sim.environment(key(args.task), arm=args.arm, posture=args.posture, hand=args.hand,
                               views=args.views, **options) as (case, env):
        from precisionbench import Harness
        from precisionbench.evaluation import factory
        from milli_living import VERSION
        seed = env.prepare(args.seed)
        if example:
            from milli_living.reference import example as plan_example
            plan = plan_example(env, args.fault)
            env.protocol = replace(env.protocol, horizon=len(plan.commands)).validate()
        options["horizon"] = env.protocol.horizon
        port = env.interface()
        if example:
            it = iter(plan.commands)
            fn, skills = lambda observation: next(it), None
        else:
            candidate = factory(args.agent)(policy_interface(port, args))
            fn, skills = candidate if isinstance(candidate, tuple) else (candidate, None)
        dest.mkdir(parents=True)
        write(dest / "layout.json", env.manifest)
        write(dest / "interface.json", asdict(port))
        tag = dict(
            track=VERSION, revision=port.version, case=dict(key=case.task, arm=case.arm), seed=seed,
            runner=milli.VERSION, build=milli.BUILD, release=sha(milli.HERE / "inventory.json"),
            interface_sha=sha(dest / "interface.json"),
            posture=args.posture, hand=args.hand, views=args.views, label=args.label,
            layout_sha=sha(dest / "layout.json"), options=options, method=args.agent,
            budget="example" if example else "diagnostic" if args.frames else "full-budget",
            privileged=example or args.observation == "state", control_hand=port.control_hand,
            capture=args.record)
        if example:
            tag["example_fault"] = args.fault
        if args.on_demand:
            from demand import MODE, DemandHarness
            tag["exposure_mode"] = MODE
        visual_profile.record(tag)
        write(dest / "launch.json", tag)
        stream = Stream(env, dest, port, tag) if args.record else None
        try:
            stream, fn, skills = attach(stream, fn, skills, port, args)
            if args.on_demand:
                h = DemandHarness(env, stream, fn, skills)
            else:
                h = Harness(stream if stream is not None else env, fn, skills=skills)
            with policy_session(fn):
                report = h.run(seed, save=dest / "episode.npz")
            outcome = result(report, h.rewards[-1])
            success = outcome["strict"]
            require(success == report["metrics"]["success"] and
                    h.rewards[-1] == float(success)-float(bool(outcome["fault"])), "inconsistent objective")
            env.save_trace(dest / "trace.npz")
            require(set(h.current.get("images", ())) == set(port.cameras), "wrong sensors")
            outcome.update(cameras=list(port.cameras), n_action=env.action_space.shape[0],
                           instruction=h.current["instruction"])
            if env.physics is not None:
                trace = env.contact_trace()
                with (dest / "forces.npz").open("xb") as f:
                    np.savez_compressed(f, **trace)
                write(dest / "profile.json", env.physics.cfg)
                outcome["forces"] = dict(sha=sha(dest / "forces.npz"), hz=int(trace["hz"]),
                                         samples=len(trace["samples"]), profile_sha=sha(dest / "profile.json"))
            if stream is not None:
                outcome["recording"] = stream.finish(dest, success)
            if example:
                write(dest / "reference.json", dict(sides=plan.side, phases=plan.phases[:env.ticks]))
        finally:
            if stream is not None:
                stream.close()
    write(dest / "report.json", report)
    value = dict(**tag, **outcome, archive=sha(dest / "episode.npz"), trace_sha=sha(dest / "trace.npz"),
                 elapsed=time.monotonic()-start, launch_sha=sha(dest / "launch.json"))
    write(dest / "result.json", value)
    return dict(value, directory=str(dest), metrics=report["metrics"])


def audit(args):
    """Resimulate every command. Do not import the policy or accept its verdict."""
    dest = args.directory.resolve()
    launch = load(dest / "launch.json")
    visual_profile.check(launch)
    saved = load(dest / "result.json")
    require(all(saved[k] == value for k, value in launch.items()), "launch mismatch")
    require(launch["runner"] == milli.VERSION and launch["build"] == milli.BUILD and
            launch["release"] == sha(milli.HERE / "inventory.json"), "runner release")
    for item, name in (("archive", "episode.npz"), ("launch_sha", "launch.json"),
                       ("layout_sha", "layout.json"), ("trace_sha", "trace.npz"),
                       ("interface_sha", "interface.json")):
        require(saved[item] == sha(dest / name), name+" checksum")
    with np.load(dest / "episode.npz", allow_pickle=False) as z:
        actions, rewards, hashes = z["actions"], z["rewards"], z["observations"]
        report = json.loads(str(z["report"]))
    require(load(dest / "report.json") == report, "report mismatch")
    options = dict(saved["options"])
    visual = options["observation"].startswith("rgb")
    compare = not visual or args.with_images
    require(launch.get("exposure_mode") == report["config"].get("exposure_mode") and
            ("exposure_mode" not in launch or (visual and launch["capture"])), "exposure mode")
    if not compare:
        options["observation"] = "proprio"
    seed, case = saved["seed"], saved["case"]
    with milli_sim.environment(case["key"], arm=case["arm"], posture=saved["posture"], hand=saved["hand"],
                               views=saved["views"], **options) as (_, env), ExitStack() as stack:
        from precisionbench.core import fingerprint, hash_array
        from milli_living import VERSION
        from milli_living.replay import read_trace
        require(saved["track"] == VERSION, "unsupported release")
        trace = read_trace(dest / "trace.npz")
        require(str(trace["version"]) == VERSION
                and str(trace["command"]) == env.protocol.command
                and int(trace["hz"]) == env.protocol.hz, "wrong trace protocol")
        n = saved["steps"]
        require(n == len(actions) == len(rewards) == len(hashes)-1 == report["steps"], "length")
        require(hash_array(actions) == report["action_sha256"] and
                np.array_equal(actions, trace["actions"]), "actions")
        require(fingerprint(tuple(map(str, hashes))) == report["observation_chain"], "observation chain")
        require(int(trace["seed"]) == seed == report["seed"] and str(trace["task"]) == case["key"]
                and str(trace["robot"]) == case["arm"], "source")
        if compare and "exposure_mode" in launch:
            from demand import replay_episode
            env = replay_episode(env, report, dest / "episode.npz")
            stack.callback(env.detach)
        obs, _ = env.reset(seed=seed)
        port = load(dest / "interface.json")
        interface = env.interface()
        require(port["version"] == saved["revision"] == interface.version
                and port["cameras"] == saved["cameras"] == (list(env.task.cameras) if visual else [])
                and port["control_hand"] == saved["control_hand"] == interface.control_hand
                and actions.shape[1:] == (saved["n_action"],) == env.action_space.shape,
                "observation or action interface")
        if compare:
            require(port == json.loads(json.dumps(asdict(interface)))
                    and report["config"] == json.loads(json.dumps(env.specification())),
                    "reconstructed configuration")
        require(env.manifest == load(dest / "layout.json") == report["config"]["random_layout"]
                and env.manifest["model_sha"] == str(trace["model_sha"]), "drawing mismatch")
        for i in range(n+1):
            if i:
                obs, reward, done, cut, _ = env.step(actions[i-1])
                require(rewards[i-1] == reward and (done or cut) == (i == n),
                        f"termination or reward at {i}")
            require(trace["time"][i] == env.ticks/env.protocol.hz and
                    np.array_equal(trace["qpos"][i], env.d.qpos), f"state at {i}")
            if compare:
                require(fingerprint(obs) == hashes[i], f"observation at {i}")
        if env.physics is not None:
            entry = saved.get("forces", {})
            require(entry.get("sha") == sha(dest / "forces.npz")
                    and entry.get("profile_sha") == sha(dest / "profile.json")
                    and load(dest / "profile.json") == trace.get("contact_profile") == env.physics.cfg,
                    "force or profile mismatch")
            expected = env.contact_trace()
            with np.load(dest / "forces.npz", allow_pickle=False) as data:
                require(set(data.files) == set(expected)
                        and all(np.array_equal(data[k], v) for k, v in expected.items())
                        and entry["hz"] == int(expected["hz"])
                        and entry["samples"] == len(expected["samples"]), "contact trace mismatch")
        metrics = env.report()
        require(report["metrics"] == metrics and str(trace["fault"]) == metrics["fault"] and
                metrics["success"] == saved["strict"], "verdict")
        outcome = result(report, rewards[-1])
        require(all(saved[k] == v for k, v in outcome.items()), "result mismatch")
    rec = None
    if saved["capture"]:
        from runner.capture import check_file
        rec = check_file(dest)
    return dict(verified=True, physics=True, regenerated_observations=compare, steps=n, success=saved["strict"],
                contact_samples=saved.get("forces", {}).get("samples"),
                case=case, seed=seed, recording=rec)


def replay(args):
    from PIL import Image
    dest = args.output.resolve()
    trace = args.source.resolve()
    if trace.is_dir():
        trace = trace / "trace.npz"
    if dest.exists():
        raise FileExistsError(f"choose a new output: {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with milli_sim.session():
        from milli_living.replay import play
        if args.frame is not None:
            require(dest.suffix.lower() == ".png", "use a .png filename for one frame")
            with play(trace, args.view, args.width, args.samples, args.render_threads) as player:
                data = player.frame(args.frame)
                Image.fromarray(data).save(dest)
                info = dict(view=args.view, frame=args.frame, shape=data.shape)
        else:
            require(dest.suffix.lower() == ".mp4", "use --frame N for PNG or a .mp4 filename")
            with play(trace, args.view, args.width, args.samples, args.render_threads) as player:
                info = player.video(dest, args.fps)
    return dict(output=str(dest), **info)


def stills(args):
    """Write exactly the pixels from the first policy observation."""
    from PIL import Image
    target = args.directory.resolve()
    if target.exists():
        raise FileExistsError(f"choose a fresh output: {target}")
    options = {}
    if args.contact_profile is not None:
        options["contact_profile"] = load(args.contact_profile)
        if not isinstance(options["contact_profile"], dict):
            raise ValueError("a contact profile must be a JSON object")
    with milli_sim.environment(key(args.task), arm=args.arm, observation="rgb", **options,
                               width=args.width, samples=args.samples,
                               render_threads=args.render_threads) as (case, env):
        obs, _ = env.reset(seed=args.seed)
        assert tuple(obs["images"]) == case.cameras
        target.mkdir(parents=True)
        for name, pixels in obs["images"].items():
            Image.fromarray(pixels).save(target/(name+".png"))
        write(target/"interface.json", asdict(env.interface()))
        return dict(directory=str(target), case=case.task, robot=case.arm,
                    seed=env.manifest["seed"], cameras=case.cameras)


def contact(args):
    """Sweep the instrumented replica with signed loads in both directions."""
    # session() enters the engine directory. Bind user paths in the
    # launching directory, including CSV inputs and resumed profiles.
    dest = args.directory.resolve()
    fit = args.fit.resolve(strict=True) if args.fit is not None else None
    check = args.validate.resolve(strict=True) if args.validate is not None else None
    initial = None
    if args.profile is not None:
        initial = load(args.profile)
        if not isinstance(initial, dict):
            raise ValueError("a contact profile must be a JSON object")
    with milli_sim.session():
        from milli_living.buds_bench import run
        return run(dest, initial=initial, fit=fit, validate=check,
                   mm_s=args.mm_s, deg_s=args.deg_s)


def main(argv=None):
    from milli_eval.cli import render_threads
    p = argparse.ArgumentParser(prog="milli life", description="MILLI Everyday")
    sub = p.add_subparsers(dest="operation", required=True)
    sub.add_parser("expansion", help="List the opt-in household tasks").set_defaults(fn=expansion)
    a = sub.add_parser("prototypes", help="Inspect privileged household examples and fault controls")
    a.add_argument("--seed", type=int, help="Preview layout proposals for this seed")
    a.set_defaults(fn=prototypes)
    a = sub.add_parser("models", help="Inspect product geometry and export arm-independent MJCF")
    a.set_defaults(fn=models)
    a.add_argument("design", nargs="?", help="Name from milli life models")
    a.add_argument("--contents", action="store_true", help="Include loose contents in a chest or cabinet")
    a.add_argument("directory", type=Path, nargs="?")
    a.add_argument("--seed", type=int, default=17, help="Unsigned 32-bit placement seed")
    sub.add_parser("list", help="List the six workcells and mounted cameras").set_defaults(fn=catalog)
    for name, help_text in (
            ("demo", "Replay a privileged engineering example in the physics engine"),
            ("test", "Run a policy from the home posture, with a fresh layout by default"),
            ("views", "Save only the reset observation from the mounted cameras")):
        a = sub.add_parser(name, help=help_text)
        a.set_defaults(fn=stills if name == "views" else evaluate)
        a.add_argument("task", help="see life list or life prototypes" if name == "demo" else
                       "task ID from life list or life expansion (life/ prefix optional)")
        a.add_argument("directory", type=Path)
        a.add_argument("--arm", default=None if name == "demo" else "ac", choices=available("everyday"))
        a.add_argument("--seed", type=int, default=None)
        a.add_argument("--width", type=int, default=640 if name == "views" else 320)
        a.add_argument("--samples", type=int, default=12 if name == "views" else 4)
        a.add_argument("--render-threads", "--threads", type=render_threads, default=1)
        a.add_argument("--contact-profile", type=Path, help="AirPods Pro 2 force profile JSON for earbuds")
        if name == "views":
            continue
        from milli_eval.cli import add_media
        add_media(a)
        a.add_argument("--hand", choices=("auto",), default="auto", help="all installed arms are active")
        a.add_argument("--posture", choices=("home",), default="home")
        a.add_argument("--views", choices=("mounted", "active"), default="mounted")
        a.add_argument("--label", default="local")
        a.add_argument("--observation", choices=OBSERVATIONS,
                       default="proprio" if name == "demo" else "rgb_proprio")
        a.add_argument("--chunk", type=int, default=12)
        a.add_argument("--stride", type=int, default=1)
        a.add_argument("--language", choices=("zh", "en"), default="zh")
        a.add_argument("--record", action="store_true", help="Write observations.h5")
        a.add_argument("--on-demand", action="store_true",
                       help="render scheduled RGB on first read and record sparse observations")
        if name == "demo":
            a.add_argument("--fault", default="", help="See life list or life prototypes for negative controls")
        else:
            a.add_argument("--agent", required=True, help="module:factory, hold or route")
            a.add_argument("--plugins", type=Path)
            a.add_argument("--frames", type=int, help="Set a diagnostic action budget")
            a.add_argument("--hz", type=int, default=20)
            a.add_argument("--action", choices=COMMANDS, default="joint")
    a = sub.add_parser("contact", help="Sweep or calibrate the AirPods Pro 2 force model")
    a.set_defaults(fn=contact)
    a.add_argument("directory", type=Path)
    a.add_argument("--profile", type=Path, help="initial contact profile JSON")
    a.add_argument("--fit", type=Path, help="paired signed sweeps in template.csv format")
    a.add_argument("--validate", type=Path, help="independent sweep CSV for comparison")
    a.add_argument("--mm-s", type=float, default=10., help="simulated withdrawal speed (2 to 50 mm/s)")
    a.add_argument("--deg-s", type=float, default=60., help="simulated opening speed (10 to 180 deg/s)")
    a = sub.add_parser("audit", help="Rebuild the episode from saved actions")
    a.set_defaults(fn=audit)
    a.add_argument("directory", type=Path)
    a.add_argument("--with-images", action="store_true", help="Also regenerate RGB pixel hashes")
    a = sub.add_parser("replay", help="Render a PNG or MP4 after the episode")
    a.set_defaults(fn=replay)
    a.add_argument("source", type=Path, help="Saved episode directory or trace.npz")
    a.add_argument("output", type=Path)
    a.add_argument("--view", default="review", help="review or one mounted camera name")
    a.add_argument("--frame", type=int, help="One saved state, 0 for reset, -1 for the last")
    a.add_argument("--width", type=int, default=640)
    a.add_argument("--samples", type=int, default=12)
    a.add_argument("--render-threads", "--threads", type=render_threads, default=1)
    a.add_argument("--fps", type=int, default=10)
    args = p.parse_args(argv)
    if args.operation == "models":
        if args.contents and args.design not in ("chest", "cabinet"):
            p.error("--contents requires the chest or cabinet model")
        if args.design is not None and args.directory is None:
            p.error("models DESIGN requires a new destination directory")
    if args.operation in ("models", "prototypes") and args.seed is not None and not 0 <= args.seed < 2**32:
        p.error("--seed must be a uint32")
    if args.operation == "demo" and (args.arm is None or args.seed is None):
        spec = prototypes(argparse.Namespace(seed=None))["tasks"].get(key(args.task), {})
        if args.arm is None:
            args.arm = spec.get("example_arms", ["ac"])[0]
        if args.seed is None:
            args.seed = spec.get("example_seed", 4)
    from milli_eval.cli import single
    value = single(args, "life", evaluate) if args.fn is evaluate else args.fn(args)
    print(json.dumps(value, ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
