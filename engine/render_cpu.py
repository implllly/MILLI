"""Set affinity inside a camera worker, before Blender creates its thread pool."""
import os
from pathlib import Path
import platform
import re


def _mask(spec, allowed):
    cpus = set()
    for item in spec.split(","):
        match = re.fullmatch(r"([0-9]+)(?:-([0-9]+))?", item.strip())
        if not match:
            raise ValueError(f"Invalid MILLI_RENDER_CPUS entry {item!r}")
        lo = int(match[1])
        hi = int(match[2] or lo)
        if hi < lo or hi - lo >= len(allowed):
            raise ValueError(f"Invalid or unavailable MILLI_RENDER_CPUS range {item!r}")
        cpus.update(range(lo, hi + 1))
    if not cpus <= allowed:
        raise ValueError(f"MILLI_RENDER_CPUS outside inherited affinity: {sorted(cpus - allowed)}")
    return cpus


def _read(path):
    try:
        return Path(path).read_text(encoding="ascii", errors="replace").strip()
    except OSError:
        return ""


def _arm_parts():
    for record in _read("/proc/cpuinfo").split("\n\n"):
        fields = dict(tuple(map(str.strip, line.split(":", 1)))
                      for line in record.splitlines() if ":" in line)
        try:
            yield int(fields["processor"]), (int(fields["CPU implementer"], 0),
                                              int(fields["CPU part"], 0))
        except (KeyError, ValueError):
            continue


def _ranks(allowed):
    # A partial set of readings cannot distinguish a little core from a hidden one.
    root = "/sys/devices/system/cpu"
    for field in ("cpu_capacity", "cpufreq/cpuinfo_max_freq"):
        try:
            scores = {i: int(_read(f"{root}/cpu{i}/{field}")) for i in allowed}
        except ValueError:
            continue
        if min(scores.values()) > 0 and len(set(scores.values())) > 1:
            return scores

    # Linux arch/arm64/include/asm/cputype.h, Cortex-X925 and Cortex-A725.
    # MIDR identifies each CPU even if its frequency policy is unavailable.
    parts = {}
    for i in allowed:
        try:
            midr = int(_read(f"{root}/cpu{i}/regs/identification/midr_el1"), 0)
            parts[i] = ((midr >> 24) & 255, (midr >> 4) & 4095)
        except ValueError:
            continue
    if len(parts) < len(allowed):
        for i, part in _arm_parts():
            parts.setdefault(i, part)
    ranks = {(0x41, 0xD85): 2, (0x41, 0xD87): 1}
    if all(parts.get(i) in ranks for i in allowed):
        return {i: ranks[parts[i]] for i in allowed}
    return {}


def bind_renderer(threads: int) -> tuple[int, ...]:
    """Return the worker's effective CPUs, or () without OS affinity support.

    MILLI_RENDER_CPUS is an exact mask, independent of the Cycles thread count.
    Otherwise auto prefers performance cores on ARM64, performance tries this
    on every architecture, legacy rotates by PID, and inherit skips pinning.
    """
    if type(threads) is not int or threads < 1:
        raise ValueError("Expected a positive render thread count")
    mode = os.getenv("MILLI_RENDER_AFFINITY", "auto").strip().lower()
    if mode not in {"auto", "performance", "legacy", "inherit"}:
        raise ValueError(f"Invalid MILLI_RENDER_AFFINITY {mode!r}")
    spec = os.getenv("MILLI_RENDER_CPUS", "").strip()
    if spec and mode == "inherit":
        raise ValueError("MILLI_RENDER_CPUS conflicts with MILLI_RENDER_AFFINITY=inherit")
    if not hasattr(os, "sched_getaffinity") or not hasattr(os, "sched_setaffinity"):
        if spec:
            raise RuntimeError("MILLI_RENDER_CPUS requires OS affinity support")
        return ()

    allowed = os.sched_getaffinity(0)
    if spec:
        chosen = _mask(spec, allowed)
    elif mode == "inherit" or len(allowed) <= threads:
        return tuple(sorted(allowed))
    else:
        arm = platform.machine().lower() in {"aarch64", "arm64"}
        scores = _ranks(allowed) if mode == "performance" or (mode == "auto" and arm) else {}
        groups = {}
        for cpu in sorted(allowed):
            groups.setdefault(scores.get(cpu, 0), []).append(cpu)
        # Spread concurrent workers within a tier. Fill with slower cores last.
        order = []
        for rank in sorted(groups, reverse=True):
            group = groups[rank]
            start = os.getpid() % len(group)
            order.extend(group[start:] + group[:start])
        chosen = set(order[:threads])
    if chosen != allowed:
        os.sched_setaffinity(0, chosen)
    return tuple(sorted(os.sched_getaffinity(0)))
