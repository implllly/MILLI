"""Choose the moving chain and tool orientation at a registered connector pose.

Only the robot's starting configuration may change. No fixture rounding,
reflection, pre-roll, policy observation, or use of the episode outcome.
"""
from dataclasses import asdict, replace
from functools import lru_cache

from robot_views import check_hand

PREFIX = "fx2~"


def encode(seed, hand):
    from .design import valid_seed
    check_hand(hand, "ac")
    return f"{PREFIX}{valid_seed(seed)}~{hand}"


def parse(layout, seed=None):
    _, number, hand = layout.split("~")
    bound = int(number)
    if layout != encode(bound, hand) or (seed is not None and seed != bound):
        raise ValueError("this fixed layout is bound to its registered seed")
    return bound, hand


@lru_cache(maxsize=128)
def _approaches(task, precision, variant, seed):
    from precisionbench.ethernet import TASK, nominal
    from precisionbench.fixtures import generate
    from .design import Host, Network, Placement, TypeC, TASKS
    from .planning import _select, rank

    if task not in TASKS.values() or precision != "full":
        raise ValueError("expected a full-physics AC-One connector")
    if task == TASK:
        base = nominal("ac", precision, "jitter", seed)
        ref = nominal("ac", precision, "fixture", seed)
        c = Network(**asdict(base))
        p = Placement(c.cx, c.cy, c.angle, ref.length-c.length, c.lateral-ref.lateral)
        station = "rj45"
    else:
        base = generate(task, precision, "jitter", variant, seed)
        ref = generate(task, precision, "fixture", variant, seed)
        c = (Host if base.item == "a" else TypeC)(**asdict(base))
        p = Placement(c.X, c.Y, c.angle, c.span-ref.span, c.bias-ref.bias)
        station = "usb_" + c.item

    decision = _select(station, seed, p, None, None, None, registered=c)
    result = {}
    rows = (r for r in decision.record["alternatives"] if not r["rejected"])
    for row in sorted(rows, key=rank):
        side = row["side"]
        hand = "left" if side == "L" else "right"
        if hand in result:
            continue
        branch = tuple(row["motion"]["branch"])
        if station == "rj45":
            chosen = replace(c, side=side, beta=row["pitch_deg"], flip=row["tail"], branch=branch)
        else:
            chosen = replace(c, hand=side, pitch=row["pitch_deg"], flip=int(not row["tail"]), branch=branch)
        result[hand] = chosen
        result.setdefault("auto", chosen)
    return result


def configuration(task, precision, variant, layout):
    seed, hand = parse(layout)
    choices = _approaches(task, precision, variant, seed)
    if hand not in choices:
        raise ValueError(f"No feasible {hand} approach to this fixed connector. "
                         "The fixture is unchanged. No episode was run.")
    return choices[hand]
