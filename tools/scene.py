"""Edit a MILLI layout or run its calibrated task with --task [ID]."""
import argparse
from pathlib import Path

from engine.catalog import catalog
from engine.scene import Scene


def run_task(scene, args):
    # Native sessions use the engine as cwd. Resolve user output paths first.
    images = args.rgb.resolve() if args.rgb else None
    task = None if args.task == "auto" else args.task
    observation = "rgb_proprio" if images else "proprio"
    # Several controllers seal their score until the final command.
    horizon = args.steps if args.steps and not args.view else None
    with scene.open_task(task, robot=args.robot, observation=observation, horizon=horizon) as episode:
        from precisionbench.catalog import hold
        obs, _ = episode.reset(seed=args.seed)
        port = episode.interface()
        print(f"{port.task_id} {port.robot} seed={args.seed}, "
              f"{episode.model.nu} drives, {episode.model.ncam} cameras")
        if images:
            from PIL import Image
            images.mkdir(parents=True, exist_ok=False)
            for key, frame in obs["images"].items():
                Image.fromarray(frame).save(images / (key + ".png"))
        done = False
        for _ in range(args.steps):
            obs, _, terminated, truncated, _ = episode.step(hold(obs))
            done = terminated or truncated
            if done:
                break
        if args.view:
            import mujoco.viewer
            with mujoco.viewer.launch_passive(episode.model, episode.data) as view:
                while view.is_running() and not done:
                    obs, _, terminated, truncated, _ = episode.step(hold(obs))
                    done = terminated or truncated
                    view.sync()
        score = f", strict={episode.report()['strict']}" if done else ""
        print(f"t={episode.data.time:.6g}{score}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("layout", type=Path, nargs="?")
    parser.add_argument("--list", action="store_true", help="list available assets")
    parser.add_argument("--category")
    parser.add_argument("--add", nargs=5, action="append", default=[],
                        metavar=("ASSET", "NAME", "X", "Y", "Z"))
    parser.add_argument("--remove", action="append", default=[], metavar="NAME")
    parser.add_argument("--save", type=Path)
    parser.add_argument("--export", type=Path)
    parser.add_argument("--steps", type=int, default=0)
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--unmounted", action="store_true", help="omit the reference arm")
    parser.add_argument("--task", nargs="?", const="auto", help="run a native task from this layout")
    parser.add_argument("--robot", help="registered robot for --task")
    parser.add_argument("--seed", type=int, help="layout seed for --task (default 17)")
    parser.add_argument("--rgb", type=Path, help="save the initial native camera images in a new directory")
    args = parser.parse_args()
    if args.list:
        for a in catalog().values():
            if args.category is None or a.category == args.category:
                print(f"{a.category:14} {a.id}")
        return
    if args.steps < 0:
        parser.error("--steps must be nonnegative")
    if args.task:
        if not args.layout or args.add or args.remove or args.save or args.export or args.unmounted:
            parser.error("--task needs an unmodified layout without editor options")
        args.robot = args.robot or "ac"
        args.seed = 17 if args.seed is None else args.seed
        return run_task(Scene.load(args.layout), args)
    if args.robot or args.seed is not None or args.rgb:
        parser.error("--robot, --seed and --rgb require --task")
    scene = Scene.load(args.layout, mounted=not args.unmounted) if args.layout else Scene()
    for name in args.remove:
        scene.remove(name)
    for asset, name, x, y, z in args.add:
        scene.add(asset, name=name, position=(float(x), float(y), float(z)))
    m, d = scene.compile()
    if args.steps:
        scene.step(args.steps)
    print(f"{len(scene.instances)} instances, {m.nbody} bodies, {m.njnt} joints, t={d.time:.6g}")
    for item in scene.instances:
        print(f"  {item.name} ({item.asset})")
    if args.save:
        if args.save.exists():
            raise FileExistsError(args.save)
        args.save.parent.mkdir(parents=True, exist_ok=True)
        scene.save(args.save)
    if args.export:
        scene.export_mjcf(args.export)
    if args.view:
        import mujoco.viewer
        if scene.has_external_forces:
            import time
            with mujoco.viewer.launch_passive(m, d) as view:
                while view.is_running():
                    start = time.monotonic()
                    scene.step(max(1, round(.01 / scene.timestep)))
                    view.sync()
                    time.sleep(max(0, .01 - (time.monotonic() - start)))
        else:
            mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
