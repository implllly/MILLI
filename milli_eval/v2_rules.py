"""Executable evidence contract shared by both domains of MILLI Protocol v3."""
from dataclasses import dataclass
from typing import Callable

from .common import require
from .dimensions import AXES

GATES = ("quality", "verification", "validity", "safety")
FUNCTION = AXES + ("quality", "verification")
GROUPS = AXES + GATES + ("diagnostic",)
PASS, FAIL, BLOCKED, NA, UNKNOWN, INVALID = "PASS", "FAIL", "NOT_REACHED", "N/A", "UNKNOWN", "INVALID"


@dataclass(frozen=True)
class Rule:
    key: str
    group: str
    source: str
    requirement: str
    unit: str
    window: str
    test: Callable
    requires: tuple = ()

    def spec(self):
        return dict(key=self.key, group=self.group, source=self.source, requirement=self.requirement,
                    unit=self.unit, window=self.window, requires=list(self.requires))


def validate(rules):
    """One owner per check, with explicit acyclic prerequisites."""
    by_key = {r.key: r for r in rules}
    require(len(by_key) == len(rules) and any(r.group in AXES for r in rules),
            "duplicate rule or no capability")
    pending = set(by_key)
    while pending:
        ready = {key for key in pending if not pending.intersection(by_key[key].requires)}
        require(ready, "cyclic rule prerequisites")
        for key in ready:
            rule = by_key[key]
            require(rule.group in GROUPS and callable(rule.test) and
                    all(isinstance(s, str) and s.strip() for s in
                        (key, rule.source, rule.requirement, rule.unit, rule.window)) and
                    set(rule.requires) <= by_key.keys(), "invalid rule "+str(key))
            if rule.group != "diagnostic":
                require(all(by_key[k].group != "diagnostic" for k in rule.requires),
                        "a diagnostic cannot block acceptance: " + key)
        pending -= ready
    return by_key


def flag(state):
    return {PASS: True, FAIL: False, BLOCKED: False}.get(state)


def conjunction(states):
    # A known violation decides a conjunction even if a separate check is unmeasured.
    states = set(states) - {NA}
    return next((s for s in (INVALID, FAIL, BLOCKED, UNKNOWN, PASS) if s in states), NA)


def evaluate(by_key, metrics, *, missing=None, skipped=()):
    """No verdict is inferred from native strict or success. Missing is not failure."""
    outcomes = {}

    def visit(key):
        if key in outcomes:
            return outcomes[key]
        rule = by_key[key]
        prior = conjunction(visit(k) for k in rule.requires)
        if missing:
            result = missing
        elif key in skipped or prior in (FAIL, BLOCKED):
            result = BLOCKED
        elif prior in (INVALID, UNKNOWN):
            result = prior
        else:
            try:
                value = rule.test(metrics)
            except (KeyError, IndexError, TypeError, ValueError, OverflowError, ZeroDivisionError):
                value = None
            if type(value) is bool:
                result = PASS if value else FAIL
            elif value is None:
                result = UNKNOWN
            else:
                require(isinstance(value, str) and value in (BLOCKED, INVALID, UNKNOWN), "invalid result "+key)
                result = value
        outcomes[key] = result
        return result

    for key in by_key:
        visit(key)
    groups = {g: conjunction(outcomes[k] for k, r in by_key.items() if r.group == g)
              for g in GROUPS}
    if groups["validity"] == FAIL or any(groups[g] == INVALID for g in AXES + GATES):
        groups = {g: INVALID if v != NA else NA for g, v in groups.items()}
    # An interrupted attempt is observable but cannot poison a later result.
    # Keep eligibility separate, so a real collision still bars strict success.
    functional = conjunction(groups[g] for g in FUNCTION)
    verdict = conjunction((functional, groups["safety"], groups["validity"]))
    diagnostics = {k: v for k, v in outcomes.items() if by_key[k].group == "diagnostic"}
    required = [(k, v) for k, v in outcomes.items() if k not in diagnostics]
    return dict(strict=verdict, functional=functional, diagnostics=diagnostics, groups=groups, checks=outcomes,
                failed=[k for k, v in required if v == FAIL and verdict != INVALID],
                invalid=[k for k, v in required if v == FAIL and by_key[k].group == "validity"],
                not_reached=[k for k, v in required if v == BLOCKED],
                unknown=[k for k, v in required if v == UNKNOWN])
