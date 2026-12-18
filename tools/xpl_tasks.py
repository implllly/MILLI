"""Discover MILLI's scored environments and create native, deterministic evaluation suites."""
from collections import Counter
from copy import copy
from functools import lru_cache

from engine.milli_robots import resolve
from milli_eval import protocol_v2
from milli_eval.common import TASKS, require


# These policies use client-side memory, scheduling or nonstandard RPCs.
# Keep the list explicit. Unfamiliar policies can opt in with --deploy_loop.
CUSTOM_LOOPS = frozenset({
    "G05", "JoyAI_VL", "Meituan_Robotics_0", "Mem_0", "MotuBrain2_0", "OpenDM",
    "Q0_Preview", "Simate_beta", "Spark_0", "VPP2", "WallX",
})


def agent(args):
    custom = getattr(args, "deploy_loop", None)
    if custom is None:
        custom = getattr(args, "policy_name", None) in CUSTOM_LOOPS
    if custom:
        return "milli_xpl_deploy:make"
    return "milli_xpl:stream" if getattr(args, "stream", False) else "milli_xpl:make"


def add_task_args(parser):
    parser.add_argument("--tasks", help="comma-separated MILLI IDs or all, industrial, everyday")
    parser.add_argument("--seeds", help="explicit comma-separated layout seeds, reused for each task")
    parser.add_argument("--domain", choices=("industrial", "everyday"), help="restrict task selection")


@lru_cache(maxsize=1)
def registry():
    """Join scoring rules with native station metadata, without resetting a scene."""
    from milli_sim import session
    with session():
        import milli_living as life
        from milli_layouts import describe as industrial
        from precisionbench.catalog import BY_NAME
        from precisionbench.evaluation import seconds

        index = protocol_v2.catalog()
        require({t["native_id"] for t in index.values() if t["domain"] == "everyday"}
                == set(life.TASKS) | set(life.EXPANSION), "Everyday registry differs from scoring")
        require({t["native_id"] for t in index.values() if t["domain"] == "industrial"}
                == set(range(1, len(TASKS))), "industrial registry differs from scoring")
        entries = {}
        for name, spec in index.items():
            everyday = spec["domain"] == "everyday"
            case = life.Case(spec["native_id"], "") if everyday else industrial(spec["native_id"])
            side = "LR" if everyday else BY_NAME[case.task].side
            chain = {"LR": "both", "R": "right"}.get(side, "single")
            configs = {}
            for robot in spec["robots"]:
                model = resolve(robot)
                dual = model.dual and (everyday or side == "LR")
                joints = model.dof
                configs[robot] = f"milli_{'dual' if dual else 'single'}{joints}"
            entries[name] = dict(task=name, native_id=spec["native_id"], domain=spec["domain"],
                                 en=spec["en"], zh=spec["zh"], criteria=list(spec["criteria"]),
                                 track="life" if everyday else "random", start=case.start,
                                 seconds=case.scene.seconds if everyday else seconds(case),
                                 robots=spec["robots"], env_cfg_by_robot=configs, ac_chain=chain)
        return entries


def _items(value):
    items = [s.strip() for s in value.split(",")]
    require(all(items), "empty item in task or seed list")
    return items


def canonical_task(key):
    """Resolve an industrial number, an Everyday key or a task slug."""
    key = str(key)
    if key.isdecimal():
        require(1 <= int(key) < len(TASKS), f"invalid industrial task number {key}")
        return TASKS[int(key)]
    name = key.removeprefix("life/")
    require(name in registry() and (key == name or registry()[name]["track"] == "life"),
            f"unknown MILLI task {key}. See milli xpl tasks")
    return name


def _compatible(spec, args):
    arm = getattr(args, "arm", None)
    hand = getattr(args, "hand", "auto")
    options = [robot for robot, cfg in spec["env_cfg_by_robot"].items()
               if cfg == args.env_cfg_type and (not arm or robot == arm)]
    if hand != "auto":
        # M3 is always a right-handed control chain. Other single AC-One
        # stations validate the requested hand against the sampled layout.
        options = [r for r in options if r == "ac" and spec["track"] == "random"
                   and args.env_cfg_type == "milli_single6"
                   and not (hand == "left" and spec["ac_chain"] == "right")]
    return options


def task_listing(args):
    """A discovery query lists incompatible tasks too, with their actual configurations."""
    domain = getattr(args, "domain", None)
    selection = getattr(args, "tasks", None) or "all"
    if selection in ("industrial", "everyday"):
        require(not domain or domain == selection, "conflicting task domains")
        domain = selection
        selection = "all"
    names = list(registry()) if selection == "all" else [canonical_task(k) for k in _items(selection)]
    require(len(names) == len(set(names)), "duplicate MILLI task")
    entries = []
    for name in names:
        spec = registry()[name]
        if domain and domain != spec["domain"]:
            require(selection == "all", f"{name} is outside the requested domain")
            continue
        entries.append(dict(spec, compatible_robots=_compatible(spec, args)))
    return dict(version=protocol_v2.VERSION, rules_sha256=protocol_v2.digest(),
                tasks=len(entries), compatible_tasks=sum(bool(e["compatible_robots"]) for e in entries),
                env_cfg_type=args.env_cfg_type, by_domain=dict(Counter(e["domain"] for e in entries)),
                robot_tasks=sum(len(e["robots"]) for e in entries), entries=entries)


def _seeds(args, manifest, tasks):
    explicit = getattr(args, "seeds", None)
    require(args.episodes > 0, "expected a positive episode count")
    if explicit is not None:
        seeds = [int(s) for s in _items(explicit)]
        require(len(set(seeds)) == len(seeds), "duplicate layout seed")
        require(args.episodes in (1, len(seeds)), "episode count does not match --seeds")
    if manifest is not None:
        require([e["task"] for e in tasks] == [manifest["task"]],
                "manifest only covers its own held-out task. Use an explicit plan for other tasks")
        require(manifest.get("config", args.env_cfg_type) == args.env_cfg_type
                and manifest.get("action_type", args.action_type) == args.action_type,
                "manifest robot or action type mismatch")
        rows = manifest.get("episodes", []) + manifest["held_out"]
        for key in ("seed", "layout_id"):
            values = [row[key] for row in rows if key in row]
            require(len(set(values)) == len(values), f"duplicate {key} across split")
        held = [row["seed"] for row in manifest["held_out"]]
        if explicit is None:
            require(args.episodes <= len(held), "episode count exceeds the held-out split")
            seeds = held[:args.episodes]
        require(set(seeds) <= set(held), "explicit seeds must come from the held-out split")
    elif explicit is None:
        require(0 <= args.seed and args.seed + args.episodes <= 2**32, "invalid layout seed range")
        seeds = range(args.seed, args.seed + args.episodes)
    require(all(type(s) is int and 0 <= s < 2**32 for s in seeds), "expected uint32 layout seeds")
    return seeds


def suite(args, manifest=None):
    """Build a native defaults/cases document. Each case uses a fresh MILLI worker."""
    selection = getattr(args, "tasks", None)
    if not selection and not getattr(args, "domain", None):
        selection = args.task_name
    query = copy(args)
    query.tasks = selection
    listing = task_listing(query)
    broad = selection in (None, "all", "industrial", "everyday")
    tasks = []
    for spec in listing["entries"]:
        if spec["compatible_robots"]:
            tasks.append(spec)
        elif not broad:
            raise ValueError(f"{spec['task']} incompatible with {args.env_cfg_type}, arm or hand. "
                             f"Expected {spec['env_cfg_by_robot']}")
    require(tasks, "no compatible tasks for this model, robot and hand")
    seeds = _seeds(args, manifest, tasks)
    hz = getattr(args, "hz", None)
    hz = hz if hz is not None else (manifest or {}).get("frequency", 20)
    require(hz in (5, 10, 20, 25, 40, 50, 100, 200, 500)
            and (hz <= 50 or all(t["task"] != "rj45" for t in tasks))
            and (hz <= 200 or all(t["track"] == "life" for t in tasks)), "unsupported control rate")
    frames = getattr(args, "frames", None)
    budget = min(int(t["seconds"] * hz) for t in tasks)
    require(frames is None or 1 <= frames <= budget, "invalid diagnostic duration for selected tasks")
    options = dict(language=getattr(args, "language", "en"), agent=agent(args),
                   action={"joint": "joint", "ee": "pose_base"}[args.action_type],
                   observation=getattr(args, "observation", "rgb_proprio"), hz=hz,
                   chunk=getattr(args, "chunk", 12), stride=getattr(args, "stride", 1),
                   width=args.width, samples=args.samples)
    require(1 <= options["chunk"] <= 64 and 1 <= args.threads <= 64, "bad chunk or thread count")
    if options["observation"].startswith("rgb"):
        require(96 <= args.width <= 2048 and args.width % 16 == 0 and 1 <= args.samples <= 512
                and 1 <= options["stride"] <= (frames or budget), "invalid RGB settings")
    if frames is not None:
        options["frames"] = frames
    cases = []
    for spec in tasks:
        entry = dict(track=spec["track"], arm=spec["compatible_robots"][0])
        if entry["track"] == "life":
            entry.update(task=spec["task"], threads=args.threads)
        else:
            entry.update(number=spec["native_id"], render_threads=args.threads, hand=getattr(args, "hand", "auto"))
        if len(tasks) == 1:
            options.update(entry)
            entry = {}
        cases.extend(dict(entry, seed=seed) for seed in seeds)
    return dict(defaults=options, cases=cases)
