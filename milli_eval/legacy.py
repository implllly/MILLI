"""Copy originals into a *new* bundle. Never replay actions to manufacture a legacy global."""
from pathlib import Path
import shutil

from .cli import entry, initialize
from .common import load, local, require, sha, token

RAW_FILES = set(("episode.npz report.json result.json interface.json launch.json observations.h5 states.h5 "
                 "trace.npz layout.json forces.npz profile.json audit.json partial.json error.json "
                 "states.h5.partial observations.h5.partial").split())


def _cases(src):
    if (src/"result.json").is_file():
        return [(src, None)]
    dirs = {p.name: p for p in src.iterdir() if p.is_dir() and (p/"result.json").is_file()}
    if (src/"plan.json").is_file():
        doc = load(local(src, "plan.json"))
        require(isinstance(doc.get("cases"), list) and doc["cases"], "unsupported archive plan")
        pairs = []
        seen = set()
        for case in doc["cases"]:
            n, seed = case["number"], case["seed"]
            require(type(n) is int and type(seed) is int, "invalid legacy case")
            key = f"{n:02d}-{seed}"
            require(key not in seen, "duplicate legacy case")
            seen.add(key)
            pairs.append((local(src, key), case))
        require(set(dirs) <= seen, "unplanned episode in source")
        return pairs
    require(dirs, "expected one raw episode or an archive of raw episodes")
    return [(local(src, name), None) for name in sorted(dirs)]


def _source_job(folder, case, label, cameras):
    if (folder/"result.json").is_file():
        r = load(local(folder, "result.json"))
        c = r["case"]
        kind = "life" if c["key"].startswith("life/") else "random" if "layout_sha" in r else "fixed"
        opts = dict(key=c["key"], number=c.get("number"), seed=r.get("seed"), arm=c["arm"], task=c["key"])
        if kind != "life":
            opts.update(on_demand=r.get("exposure_mode") == "on-demand-v1",
                        render_threads=r.get("options", {}).get("render_threads", 1))
        if case:
            if "placement" in case:
                require(load(local(folder, "layout.json")) == case, "legacy layout differs from plan")
            require(kind == "random" and case["number"] == c["number"] and case["seed"] == r["seed"] and
                    case.get("arm", c["arm"]) == c["arm"], "legacy case disagrees with plan")
    else:
        require(case, "cannot identify legacy episode")
        kind, opts = "random", dict(number=case["number"], seed=case["seed"], arm=case.get("arm", "ac"))
    job = entry(kind, opts, prefix=label+"-", variant=label)
    if cameras is not None:
        job["legacy_cameras"] = list(cameras)
    return job


def _copy(src, dest):
    require(not src.is_symlink() and src.is_file(), "regular files required")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with src.open("rb") as source, dest.open("xb") as out:
        shutil.copyfileobj(source, out, 1 << 20)
    require(sha(src) == sha(dest), "source changed while copying")


def import_runs(root, sources, cfg, cameras):
    labels, pending, origins = set(), [], []
    for item in sources:
        label, sep, path = item.partition("=")
        require(sep and path and token(label).casefold() not in labels, "expected distinct VARIANT=DIR")
        labels.add(label.casefold())
        src = Path(path).resolve(strict=True)
        require(src.is_dir() and src != root and src not in root.parents and root not in src.parents,
                "source and output must be separate")
        origins.append((label, src))
        for folder, case in _cases(src):
            require(not folder.is_symlink(), "symlinked episode")
            pending.append((_source_job(folder, case, label, cameras), folder))
    initialize(root, [j for j, _ in pending], cfg)
    for label, src in origins:
        for name in ("plan.json", "summary.json", "episodes.csv"):
            if (src/name).is_file():
                _copy(local(src, name), local(root, f"records/provenance/{label}/{name}"))
    for job, folder in pending:
        if folder.is_dir():
            for name in sorted(RAW_FILES):
                if (folder/name).is_file():
                    _copy(local(folder, name), local(root, job["raw"]+"/"+name))
