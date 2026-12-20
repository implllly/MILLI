"""Protocol v2 evidence for industrial tasks 01–09, without running a grader.

All names are paths below the native report's metrics. Keep the observer's units
and precision, including tick indices and unscaled ratios. A missing raw value
is never reconstructed from a verdict or a similar-looking endpoint.
"""
from collections.abc import Mapping

from .common import TASKS
from .v2_precision import _lift
from .v2_rules import Rule


# Native USB-A/C and ICSP checks correspond to different physical observers,
# even when they share a check name. See usbbay/qualify and throughhole/audit.
_USB = {
    "pickup": "pick_tick stop_tick duration_carried_s vertical_lift_mm unsupported_ticks dt",
    "carry": "duration_carried_s vertical_lift_mm unsupported_ticks dt",
    "depth": "depth_range_mm depth_target_mm",
    "alignment": "max_lateral_mm rotation_deg",
    "contacts": "contact_count desired_contacts pin_minimum_N wrong_pair_N",
    "retained": "at_stop_N detent_min_N",
    "stationary": "settled_um ticks dt",
    "released": "jaw_separation_from_part_mm pad_residual_N",
    "no_strike": "unplanned_robot_N fixture_N forbidden fixture_pair",
    "force": "stop_peak_N peak_jaw_N",
    "travel": "max_backing_travel_mm",
    "resolution": "max_internal_um max_signal_um max_all_um internal_pair worst_pair",
    "solver": "max_iterations",
    "isolated": "shield_to_land_N",
    "backed": "rear_spring_N",
}
_ICSP = {
    "pickup": "duration_gripped_s vertical_lift_mm dt",
    "carry": "duration_gripped_s vertical_lift_mm unsupported_ticks dt",
    "complete": "present",
    "through_all": "through emergence_mm radial_clearance_um pin_to_hole",
    "tilt": "maximum_tilt_deg",
    "flush": "lower_face_mm",
    "stable": "settled_um ticks dt",
    "supported": "load_min_N",
    "release": "pad_residual_N",
    "no_incident": "interference_N forbidden",
    "peak_pin": "peak_pin_um",
    "all_contacts": "peak_all_um deepest",
    "load": "thrust_peak_N",
    "solver": "peak_iter",
}
_RJ45 = {
    "pins": "pin_min",
    "control": "min_grip grip_samples grip_recovered grip_longest_ms grip_loss_ms",
    "released": "airgap_mm",
    "free": "bad",
    "quality": "peak_um mate_um pair",
    "pull": "service_min_x service_min_pin pull_x pull_min_pin pull_catch pull_wrong_max",
}


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _take(out, record, names, prefix="detail."):
    for key in names.split():
        if key not in record:
            continue
        value = record[key]
        # An event timestamp can explicitly be null when the event never occurred.
        if value is None or type(value) in (float, int, bool):
            out[prefix + key] = value
        elif isinstance(value, (tuple, list)) and all(
                x is None or type(x) in (float, int, bool, str) for x in value):
            out[prefix + key] = list(value)


def _index(out, record, key, indices, prefix="detail.detail."):
    sequence = record.get(key)
    if isinstance(sequence, (list, tuple)):
        for i in indices:
            if i < len(sequence) and (sequence[i] is None or type(sequence[i]) in (int, float)):
                out[f"{prefix}{key}[{i}]"] = sequence[i]


def _flag(out, checks, key):
    # The M3 observer emits literal keys such as "drive.angle".
    if type(checks.get(key)) is bool:
        out["detail.checks." + key] = checks[key]


def _rj45(out, metrics, detail, checks, key):
    if key == "feed_lift":
        if _lift(metrics) is not None:
            _take(out, metrics, "feed_lift elapsed_s", "")
    elif key == "audit_depth":
        _index(out, metrics, "final_pose_mm_deg", (0,), "")
        # At the rounded threshold, the existence of the native audit matters.
        if checks and out.get("final_pose_mm_deg[0]") in (None, 11.69):
            for name in ("pins", "released", "lock"):
                _flag(out, checks, name)
    elif key in ("depth", "latch"):
        if "seating" in detail:
            readings = "min_depth_mm max_depth_mm" if key == "depth" else "tab_min_deg tab_abs_deg"
            _take(out, _mapping(detail["seating"]), readings, "detail.seating.")
        else:
            # Legacy lock is a conjunction. Do not synthesize a depth range
            # from final_x or use a tab angle measured during the later pull.
            _flag(out, checks, "lock")
            if key == "depth":
                _take(out, detail, "final_x")
    elif key in ("solver", "pull_solver"):
        _take(out, detail, key + " solver_limit")
        if key == "solver":
            _take(out, detail, "solver_warning")
        if (detail.get(key) is None or detail.get("solver_limit") is None
                or (key == "solver" and detail.get("solver_warning") is None)):
            _flag(out, checks, "quality" if key == "solver" else "pull")
    elif key == "pull_overlap":
        _take(out, detail, "pull_peak_um")
        if not out and checks.get("pull") is True:
            _flag(out, checks, "pull")
    elif key == "pull":
        _take(out, detail, _RJ45[key])
        if "service_min_x" not in detail and "pull_wrong_max" not in detail:
            _take(out, detail, "service_x")
            if checks.get("pull") is True:
                _flag(out, checks, "pull")
    elif key in _RJ45:
        _flag(out, checks, key)
        _take(out, detail, _RJ45[key])


# fastener/grade.py exports peak_overlap_um from observer columns 36:48.
# Index 0 is the global peak and cannot replace a peak at a particular contact.
_OVERLAP = {
    "jaw_penetration": (1, 2, 3, 9, 10), "socket": (4, 5), "thread": (6,),
    "guide": (7,), "head": (8,), "feeder": (11,),
}
_ACTUATION = {"speed": "speed_ratio", "effort": "effort_ratio", "travel": "travel_excess"}
_M3 = {
    "solver": "peak_solver", "speed": "peak_speed", "effort": "peak_effort",
    "withdrawn": "tcp_distance_mm",
}
_TRANSPORT = {
    "pickup": "pickup gripped raised", "engaged": "engaged",
    "pocket": "source", "cap_clamp": "gripped", "airlift": "raised", "arrived": "arrival",
    # entrance marks reaching the guide, not the first measured engagement.
    "held_across": "raised entrance max_air_gap_ticks",
    "controlled_entry": "entrance held_in_hole max_guide_gap_ticks",
    "unsupported_by_gripper": "stable",
}
_HALF = {
    "maintained": "depth_mm tilt_deg tip_offset_mm load_average_N opening",
    "part_still": "end_range_um",
}
_ROTARY = {
    "tool_drive": "tool_motion tool_quarters",
    "angle": "turns", "pitch": "pitch_mm", "tool_engaged": "first_engagement",
    "grasp_motion": "gripped_motion", "driven": "loaded_motion quarter_turns_with_contact",
    "depth": "depth_mm", "tilt": "tilt_deg", "drift": "end_range_um",
    "key_removed": "key_clearance_mm",
}
_STORE = {
    "stored_key": "key_released end_rack_load_N",
    "pocket_clearance": "clear above_supply",
    "transfer": "load_transferred",
    "location": "end_feed_error_mm", "depth": "end_feed_depth_mm",
    "steady_key": "key_drift_um", "steady_bolt": "bolt_drift_um",
    "loaded": "end_feed_support_N",
}
_STAGES = {"transport": _TRANSPORT, "half": _HALF, "drive": _ROTARY, "undo": _ROTARY, "store": _STORE}


def _fastener(out, metrics, detail, checks, key):
    # Until the fully driven event, back_at_thread_start is an initialization
    # placeholder. On an exhausted cycle store=False means no storage interval.
    stage, _, name = key.partition(".")
    placeholder = ((key == "back_at_thread_start" and checks.get("fully_driven") is False)
                   or (stage == "store" and checks.get("store") is False))
    if not placeholder:
        _flag(out, checks, key)
    data = _mapping(detail.get("detail"))
    if key in _OVERLAP:
        _index(out, data, "peak_overlap_um", _OVERLAP[key])
    if key in _ACTUATION:
        _take(out, _mapping(metrics.get("actuation")), _ACTUATION[key], "actuation.")
    if key in _M3:
        _take(out, data, _M3[key], "detail.detail.")
    if key in ("fully_driven", "back_at_thread_start"):
        _index(out, data, "cut_ticks", (1,) if key == "fully_driven" else (2,))
    if stage in _STAGES:
        fields = _STAGES[stage].get(name, "")
        # During driving the head must bear load. During loosening the
        # support is the bore, whose reported load is an average.
        if name == "bearing":
            fields = "min_seat_N unloaded_ticks" if stage == "drive" else "load_average_N"
        _take(out, _mapping(data.get(stage)), fields, "detail.detail." + stage + ".")
    timed = (stage == "transport" or key in ("fully_driven", "back_at_thread_start")
             or name in ("tool_engaged", "stored_key", "pocket_clearance", "transfer"))
    if timed and any(path.startswith("detail.detail.") for path in out):
        _take(out, data, "dt", "detail.detail.")


def measurements(task, rule, metrics):
    """Return the available native readings for one v2 precision rule."""
    if type(task) is int and 1 <= task <= 9:
        task = TASKS[task]
    if not isinstance(rule, Rule) or not isinstance(metrics, Mapping):
        return {}
    key = rule.key
    detail = _mapping(metrics.get("detail"))
    checks = _mapping(detail.get("checks"))
    out = {}
    if task == "rj45":
        _rj45(out, metrics, detail, checks, key)
    elif task in ("usb-c", "usb-a", "icsp"):
        fields = _ICSP if task == "icsp" else _USB
        if key in fields:
            _flag(out, checks, key)
            _take(out, detail, fields[key])
    elif task in TASKS[4:9]:
        _fastener(out, metrics, detail, checks, key)
    if rule.group == "diagnostic" and "diagnostics" in detail:
        out.pop("detail.checks." + key, None)
        value = _mapping(detail["diagnostics"]).get(key)
        if type(value) is bool:
            out["detail.diagnostics." + key] = value
    if key not in checks:
        if key == "pickup":
            _flag(out, checks, "carry")
        elif key == "transport.pickup":
            for original in ("transport.cap_clamp", "transport.airlift"):
                _flag(out, checks, original)
        elif key in ("drive.tool_drive", "undo.tool_drive"):
            _flag(out, checks, key.replace("tool_drive", "driven"))
    return out
