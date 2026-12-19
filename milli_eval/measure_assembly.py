"""Read-only witnesses for the industrial assembly rules (tasks 10–33).

Names are relative to the native grade in metrics.detail. An @ prefix selects
the outer metrics record. The named check is always read directly. A tuple
instead lists a split measurement and its original conjunction, which must
remain visible even when it is false or the separate reading is absent.
Additional readings give context, never a reconstruction of a physical gate.
"""
from collections.abc import Mapping
from math import isfinite

from .v2_rules import Rule


# precisionbench/actuation.Rated._finish and metrology/acone.summary
_ACTUATION = {
    "ac_speed": "@actuation.speed_ratio @actuation.peak_v @actuation.speed_ticks @actuation.joint_names",
    "ac_effort": "@actuation.effort_ratio @actuation.peak_force @actuation.force_ticks @actuation.joint_names",
    "ac_travel": "@actuation.position_excess @actuation.joint_names",
}

# flexlock/audit.grade and flexlock/bench.release_tests
_FFC = {
    **_ACTUATION,
    "start": "@start_part_mm",
    "pickup": "carry_ms max_lift_mm",
    "carry": "carry_ms transport_gap_ms max_lift_mm",
    "open": "open_deg",
    "level": "parallel_deg",
    "depth": "depth_mm corners_mm lateral_mm angle_deg max_feed_mm backslide_mm stop_N",
    "correct": "contacts min_contact_N wrong_N substrate_N",
    "paddle": "lift_N peak_paddle_N peak_lid_N",
    "locked": "closed_deg cam_min_N",
    "proof": "loaded_ms pull_ms pull_peak_N",
    "loaded_proof": "time_to_proof_s uninterrupted_load_ms measured_pull_ms pull_peak_N",
    "continuity": "gap_until_proof_ms smallest_hold_N time_to_proof_s",
    "release": "last_jaw_N off_clearance_N",
    "stable": "stationary_um ticks dt",
    "tools": ("fingers_wrong_N tool_collision_N tool_pair obstruction_N obstruction_pair "
              "flex_pinch_N inverted_touch_N"),
    "flex": "bend_deg twist_deg",
    "no_tool_overload": "peak_hold_N jaw_peak_N",
    "overlap": ("peak_um pair", "numeric"),
    "crown_overlap": ("crowns_um", "numeric"),
    "solver_ok": ("iterations", "numeric"),
}

# edgekey/grade.measures and edgekey/station.v1_score
_BOARD = {
    **_ACTUATION,
    "feed": "@start_part_mm pick_time_s",
    "pickup": "pick_time_s slot_entry_s lift_mm",
    "carry": "pick_time_s key_entry_s transport_gap_ms lift_mm",
    "angle": "first_pitch_deg key_entry_s",
    "depth": "terminal_xyz_mm trailing_xyz_mm tail_error_mm over_key_mm",
    "contacts": "contacts missing end_min_N mispair_N dielectric_end_N peak_registered min_registered",
    "alignment": "tip_angle_deg terminal_xyz_mm up_after_release_deg",
    "support": "min_boss_N retainer_force_N",
    "order": "slot_entry_s key_entry_s inclined_s support_s turn_s lock_s",
    "cam": "turn_deg post_peak_N cam_travel_mm",
    "key": "axle_peak_N key_peak_N",
    "released": "last_grip_N",
    "steady": "tip_drift_um tail_drift_um ticks dt",
    "loads": "housing_N peak_pad_N unintended_N wrong_pair minimum_spring_mm maximum_spring_mm",
    "overlap": ("overlap_um overlap_pair", "numeric"),
    "signal_overlap": ("signal_um", "numeric"),
    "solver_ok": ("solver", "numeric"),
}

# railmount/grade.judge
_RELAY = {
    **_ACTUATION,
    "from_rack": "events.grip events.clear rack_N",
    "tilted_entry": "events.clear events.hang events.bend",
    "row": "final_position_mm",
    "pose": "final_position_mm final_angles_deg",
    "bearing": "worst_support_error_N final_net_N weight_N",
    "snap": "events.bend events.seat peak_bend_mm rest_bend_mm",
    "both_undercuts": "final_hook_mm final_catch_mm rest_bend_mm",
    "two_sided_pull": "events.pull events.end_pull proof_ms min_pull_N mean_pull_N hook_mean_N catch_mean_N",
    "continuous_grip": "events.clear events.end_pull max_drop_ms",
    "unload": "events.end_pull events.release @ticks @dt",
    "withdraw": "min_pad_z_mm",
    "settled": "",
    "no_interference": "peak_interference_N other",
    "forces": "peak_pad_N peak_normal_N peak_pull_N peak_push_N",
    "overlap": "overlap_um lip_um",
    "actuator_margin": ("saturated", "numerics"),
    "solver_ok": ("iterations", "numerics"),
}

# springwire/grade.judge
_TERMINAL = {
    **_ACTUATION,
    "take": "events.grip events.lift",
    "seat": "events.lift events.enter events.clamp depth_mm min_depth_mm tilt_deg assisted",
    "correct_port": "port other_N",
    "withdraw": "events.installed events.free_end free_ms mean_clamp_N weight_N rest_N",
    "pull": "events.pull events.end_pull proof_ms min_pull_N min_reaction_N mean_pull_N mean_reaction_N",
    "hold": ("drop_ms events.lift events.end_pull hold_rule carry_single_face carry_drop_ms "
             "carry_drop_total_ms strict_drop_ms"),
    "released": "events.end_pull events.open events.installed",
    "settled": "events.installed events.free_end free_ms",
    "no_insulation_pinch": "",
    "clearance": "peak_bad_N bad",
    "grip_limit": "peak_grip_N peak_down_N peak_extraction_N",
    "part_limit": "peak_probe_N peak_load_N peak_guide_N peak_tray_N",
    "overlap": "overlap_um spring_um guide_um",
    "tail": "max_bend_deg",
    "actuator_margin": ("saturated", "numerics"),
    "solver_ok": ("iterations", "numerics"),
    "regrip": "events.installed events.free_end events.regrasp free_ms",
    "unlock": ("events.regrasp events.unlock events.escape events.clear withdrawal_ms open_fraction "
               "min_lug_N min_stroke_mm"),
    "return_grip": "events.regrasp events.deposit",
    "extract": "events.regrasp events.clear events.deposit events.release peak_extraction_N",
    "return_seat": "events.deposit events.release final_offset_mm final_position_mm weight_N",
    "return_still": "events.release @ticks @dt",
}

# spindlering/grade.judge
_BEARING = {
    **_ACTUATION,
    "take": "events.grasp events.lift peak_pick_N",
    "bore": "events.lift events.hover events.bore events.shoulder",
    "delivery": "drop_ms four_facet_fraction",
    "seat": "events.shoulder events.released",
    "weight": "support_N seat_N weight_N deviation_mm tilt_deg height_mm",
    "stable": "",
    "accidental": "incident_N other",
    "bearing_load": "peak_race_N peak_clip_N peak_feed_N peak_support_N",
    "fingers": "peak_finger_N peak_push_N peak_lift_N",
    "overlap": "overlap_um bore_um groove_um worst",
    "actuator_margin": ("fraction", "numerics"),
    "solver_ok": ("iterations", "numerics"),
    "pins": "events.released events.pins events.expand",
    "ring_lift": "events.expand events.raise_ring events.above",
    "installation": "events.above events.crossing events.aligned events.snap edge_at_mm",
    "transport": "ring_gap_ms",
    "groove": "lips_mm",
    "release_ring": "events.snap events.withdraw",
    "final_clip": "ring_tilt_deg groove_N lip_N seated_r_min_mm seated_r_max_mm z_min_mm z_max_mm margin_mm",
    "settled": "",
    "ring_load": "pin_N peak_channel_N peak_lip_N peak_land_N",
    "equal_pins": "tension_N max_span_mm",
    "uninterrupted_support": ("events.released events.withdraw support_rule support_protected "
                              "support_drop_ms support_drop_total_ms"),
    "regrasp": "events.withdraw events.regrasp",
    "proof": ("events.test events.end_test proof_ms mean_lift_N mean_clip_N mean_rise_mm "
              "mean_groove_z_N mean_lip_z_N"),
    "retained": "events.withdraw",
    "proof_grip": "events.regrasp events.reseat proof_gap_ms",
    "reseat": "events.end_test events.reseat events.retreat",
    "upper_travel": "events.withdraw events.regrasp max_up_mm",
}

# pistongland/grade.judge. The recorded duration also includes prefix ticks.
_SEAL = {
    "feed": "times_s.feeder times_s.grip times_s.lift hand_contact_N weight_N",
    "transport": "times_s.lift times_s.arrive separation_ms",
    "transfer": "times_s.arrive times_s.transfer",
    "held_then_released": "times_s.arrive times_s.transfer",
    "tools_clear": "free_distance_mm",
    "unassisted": "@ticks @dt",
    "duration": "@ticks @dt @prefix_s @elapsed_s",
    "quiet": "final_speed_mm_s",
    "no_collision": "unexpected_N",
    "overlap": "max_overlap_um end_overlap_um",
    "material": "max_strain_percent minimum_section_mm max_roll_deg max_speed_m_s",
    "force": "max_contact_N hand_contact_N push_peak_N",
    "iterations": "niter_reported",
    "speeds_and_effort": "arm_speed_ratio finger_mm_s effort_ratio",
    "gravity": "vertical_N weight_N",
    "guide": "times_s.transfer guide_normal_N end_position.centre min_final_axis_mm max_final_axis_mm",
    "no_press": "",
    "press": "times_s.transfer times_s.press times_s.expanded push_peak_N max_strain_percent",
    "pass_shoulder": "times_s.expanded times_s.land times_s.groove root_peak_N",
    "snap": "times_s.groove times_s.withdraw",
    "compression": ("seat_profile.depth seat_profile.bore seat_profile.lands seat_profile.bottom "
                    "seat_profile.top shoulder_margin_mm axial_bound_mm radial_min_mm radial_max_mm"),
    "all_sectors": "root_contacts root_normal_N guide_normal_N",
    "winding": "end_position.winding end_position.smallest_sector_deg final_roll_deg",
    "continuous_support": "times_s.withdraw strain_end root_contacts",
}

# opticalseat/grade.judge
_LENS = {
    "start": "times_s.support lens_weight_N",
    "lift": "times_s.grip times_s.lift",
    "carry": "times_s.lift times_s.over gap_lens_ms",
    "seated_without_drive": "times_s.over times_s.seated",
    "final_seat": "end_ecc_um end_height_um lens_tilt_deg seat_N lens_weight_N",
    "face_up": "lens_tilt_deg",
    "clear_zone": "min_glass_radii_mm contact_margin_mm",
    "edge_loading": "peak_glass_N",
    "glass_balance": "net_lens_contact_N lens_weight_N",
    "glass_quiet": "max_lens_drift_um",
    "free": "tool_clearance_mm",
    "settled": "@ticks @dt",
    "rated": "acone_speed_ratio acone_effort_ratio",
    "impact": "impact_N peak_force_N",
    "penetration": "max_depth_um final_depth_um",
    "solver_ok": ("max_iterations", "integration"),
    "no_clamp": "",
    "parked": "ring_weight_N",
    "ring_supply": "times_s.tray times_s.spanner times_s.extract times_s.mouth",
    "ring_transfer": "times_s.extract times_s.mouth times_s.engage gap_ring_ms",
    "order": "times_s.seated times_s.mouth times_s.engage",
    "turned": "thread.turn_deg thread.advance_mm thread.largest_step_deg",
    "driven": "thread.powered_clockwise_deg thread.drive_work_mJ",
    "helix": "thread.min_gap_mm thread.max_gap_mm thread.band_mm thread.load_time_s thread.final_gap_mm",
    "pressure": "times_s.preload times_s.locked preload_N max_preload_N",
    "six_tips": "single_tip_min_N tips_N pad_um min_spring_um max_spring_um",
    "threaded": "flank_N min_arc_deg",
    "ring_balance": "net_ring_contact_N ring_weight_N",
    "ring_pose": "end_ring_ecc_um ring_tilt_deg",
    "ring_quiet": "",
}

# wirepath/grade.judge and passage
_WIRE = {
    "feed": "events_s.start @start_part_mm",
    "grip": "events_s.grip",
    "lift": "events_s.raised",
    "transfer": "events_s.raised events_s.carried events_s.over_module",
    "routed": "final_y_at_guide_mm",
    "arc_order": "clips[].end_arc_mm",
    "all_housed": "clips[].located clips[].end_y_mm clips[].end_z_mm",
    "locked": "clips[].held clips[].end_max_mm clips[].at_end_mm clips[].final_deg",
    "retreat": "",
    "terminal": "events_s.free boot_end_mm park_error_mm resting_force_N",
    "free_time": "@ticks @dt",
    "settled": "final_line_speed_mm_s",
    "no_snag": "guide_peak_N case_peak_N",
    "tools": "inadvertent_N peak_jaw_N peak_hook_N",
    "forces": "peak_contact_N clips[].maximum_deg",
    "motion_radius": "min_radius_mm min_radius_time_s joint_at_min_radius",
    "final_radius": "min_end_radius_mm",
    "rated": "ac_speed ac_effort",
    "overlap": ("max_overlap_um", "numerical"),
    "end_overlap": ("final_overlap_um", "numerical"),
    "solver_ok": ("solver_ok", "numerical"),
    "opening": ("clips[].approach_s clips[].opened_s clips[].passed_s clips[].maximum_deg "
                "clips[].at_crossing_mm clips[].first_lip_N clips[].second_lip_N"),
    "passage": "order clips[].passed_s clips[].locked_s",
    "reclosure": "clips[].passed_s clips[].locked_s",
    "placed_before_pull": "events_s.placed",
    "lift_challenge": "events_s.tested probe.start_s probe.mean_lift_mm probe.min_lift_mm",
    "loaded_clip": "events_s.loaded probe.start_s probe.retention_N probe.min_N probe.height_mm",
    "return_after_test": "events_s.placed events_s.loaded events_s.last_unsealed events_s.free",
}

# microstage/handover.grade replaces the original stage summary with an
# exchange record. Only read the fields actually retained by this version.
_SLIDE = {
    "feed": "events_s.initial",
    "label_at_pick": "serial slot events_s.grip",
    "extracted": "events_s.lip_exit",
    "lifted": "events_s.raised",
    "held_together": "acquired_s events_s.grip events_s.lip_exit events_s.raised",
    "only_target": "neighbour_max_mm neighbour_contact_N",
    "protected_area": "peak_xface_N",
    "edge_only": "face_N",
    "tool_clear": "unintended_N",
    "off_base": "peak_to_base_N",
    "travel_limit": "largest_angle_deg peak_hood_N",
    "loading": "peak_contact_N peak_grip_N peak_tab_N peak_roller_N max_slot_push_N peak_datum_N",
    "joint_limits": "worst_speed worst_effort",
    "overlap_ok": ("overlap_ok max_overlap_um final_overlap_um", "numerical"),
    "solver_ok": ("solver_ok", "numerical"),
    "still_holding": "end_rack_mm end_yaw_deg end_tilt_deg",
    "clear_of_source": "end_rack_mm",
    "transfer": "acquired_s events_s.transport",
    "arrival": "events_s.present",
    "stage_overlap": ("stage.first_s stage.unload_s stage.longest_ms stage.gap_ms stage.maximum_share "
                      "stage.force_at_release_N stage.criterion_N stage.joint_support"),
    "gripped_to_seat": "events_s.lip_exit stage.first_s stage.unload_s stage.continuous",
    "let_go": "events_s.release",
    "spring_and_rail": "events_s.react stage.roller_N stage.datum_N",
    "aligned": "stage.valid stage.dx_mm stage.dy_mm stage.dz_mm stage.max_yaw_deg stage.max_tilt_deg",
    "supported": "stage.valid stage.vertical_N stage.lands_N",
    "held_free": "events_s.react events_s.retained stage.roller_N stage.datum_N",
    "end_installed": "events_s.retained end_relative_mm end_yaw_deg end_tilt_deg",
    "lever_first": "events_s.open events_s.guide",
    "guide_entry": "events_s.guide",
    "guided": "events_s.guide events_s.slid",
    "sequence": "events_s.slid events_s.release events_s.react",
    "open_again": "events_s.retained events_s.reopen",
    "pick_again": "events_s.reopen events_s.regrip",
    "remove": "events_s.regrip events_s.lift_again",
    "aligned_return": "events_s.outside",
    "under_lips": "events_s.outside events_s.keyed",
    "rack_overlap": ("rack.first_s rack.unload_s rack.longest_ms rack.gap_ms rack.maximum_share "
                     "rack.force_at_release_N rack.criterion_N rack.joint_support"),
    "gripped_to_rack": "events_s.lift_again rack.first_s rack.unload_s rack.continuous",
    "returned": "events_s.back end_rack_mm end_yaw_deg end_tilt_deg",
}

# datumplate/grade.evaluate and inspection
_BRIDGE = {
    "source": "events_s.stock weight_N @start_part_mm",
    "proper_face": "",
    "took": "events_s.grasp weight_N",
    "lifted": "events_s.lift",
    "held_out": "events_s.grasp events_s.lift",
    "tool_clear": "",
    "joint_limits": "arm_speed_ratio arm_effort_ratio",
    "stroke": "gauge.visits[].mean_stroke_mm",
    "loads": "peak_jaw_N max_pin_N max_load_N peak_normal_N gauge.peak_N",
    "overlap": ("depth_um", "numerical"),
    "pin_overlap": ("pin_depth_um", "numerical"),
    "solver_ok": ("solver", "numerical"),
    "held": "events_s.lift",
    "primary": "events_s.leader phase1_held_ms",
    "carried": "grip_lapse_to_primary_ms",
    "waiting": "phase1_held_ms bottom_depth_mm bottom_offset_um",
    "both_locators": "events_s.leader events_s.dual",
    "in_tolerance": "min_straight[].contained min_straight[].clearance_um min_straight[].straight_mm",
    "handover": "events_s.dual events_s.shared events_s.release sharing_ms",
    "supported_to_open": "events_s.shared events_s.release grip_lapse_to_transfer_ms",
    "let_go": "events_s.dual events_s.release",
    "settled": "events_s.release events_s.seated",
    "three_rests": "support_N total_mount_force_N weight_N",
    "datum": "support_max_height_um final_error_um end_yaw_deg end_tilt_deg",
    "gauge_after_stability": "events_s.seated gauge.visits[].first_s",
    "gauge_addresses": "gauge.recheck_limit gauge.count gauge.sequence gauge.mistarget gauge.visits[].max_error_mm",
    "ordered": "gauge.recheck_limit gauge.sequence",
    "gauge_settled": ("gauge.recheck_limit gauge.count gauge.sequence gauge.visits[].stable_s gauge.visits[].longest_ms "
                      "gauge.visits[].mean_N gauge.visits[].mean_stroke_mm gauge.visits[].mean_dz_um "
                      "gauge.visits[].mean_reaction_N gauge.visits[].stroke_balance_mN"),
    "stylus_force": "gauge.peak_N gauge.visits[].peak_N",
    "gauge_retracted": "gauge.free_um gauge.expected_um",
}

_FIELDS = {
    "ffc": _FFC,
    "m2": _BOARD,
    "din-rail": _RELAY,
    "terminal": _TERMINAL,
    "terminal-release": _TERMINAL,
    "bearing-lock": _BEARING,
    "bearing-seat": _BEARING,
    "circlip": _BEARING,
    "seal": _SEAL,
    "seal-transfer": _SEAL,
    "seal-offset": _SEAL,
    "lens-preload": _LENS,
    "lens-seat": _LENS,
    "wire-pull": _WIRE,
    "wire-clips": _WIRE,
    "wire-ordered": _WIRE,
    "slide-cycle": _SLIDE,
    "slide-extract": _SLIDE,
    "slide-seat": _SLIDE,
    "slide-guide": _SLIDE,
    "gauge-inspect": _BRIDGE,
    "gauge-lift": _BRIDGE,
    "gauge-first": _BRIDGE,
    "gauge-seat": _BRIDGE,
}


def _scalar(value):
    return value is None or type(value) is int or (type(value) is float and isfinite(value))


def _read(out, obj, prefix, path):
    """Retain explicit nulls (e.g. a visit never occurred), but omit missing paths."""
    if not isinstance(obj, Mapping):
        return
    field, _, rest = path.partition(".")
    key = field.removesuffix("[]")
    if key not in obj:
        return
    value = obj[key]
    name = prefix + key
    if field.endswith("[]"):
        if isinstance(value, (tuple, list)):
            for i, item in enumerate(value):
                _read(out, item, f"{name}[{i}].", rest)
    elif rest:
        _read(out, value, name + ".", rest)
    elif prefix.endswith(("checks.", "diagnostics.")) or key in {
            "solver_ok", "overlap_ok", "order", "joint_support", "continuous",
            "valid", "held", "located", "contained", "assisted", "carry_single_face", "support_protected"}:
        if type(value) is bool or value is None:
            out[name] = value
    elif isinstance(value, (list, tuple)):
        labels = key.endswith("pair") or key == "joint_names"
        if all(_scalar(v) or (labels and isinstance(v, str)) for v in value):
            out[name] = list(value)
    elif _scalar(value) or (key in {"bad", "other", "worst", "serial", "hold_rule", "support_rule", "outcome_rule"} and isinstance(value, str)):
        out[name] = value


def measurements(task, rule, metrics):
    """Return the recorded native fields behind one assembly Rule, without scoring."""
    if not isinstance(task, str) or not isinstance(rule, Rule) or not isinstance(metrics, Mapping):
        return {}
    if not isinstance(rule.key, str):
        return {}
    spec = _FIELDS.get(task, {}).get(rule.key)
    if spec is None:
        return {}
    detail = metrics.get("detail", metrics)
    prefix = "detail." if "detail" in metrics else ""
    fields, check = spec if isinstance(spec, tuple) else (spec, rule.key)
    out = {}
    if rule.group == "diagnostic" and "diagnostics" in detail:
        _read(out, detail, prefix, "diagnostics." + check)
    else:
        _read(out, detail, prefix, "checks." + check)
        if (task in ("ffc", "m2") and check == "pickup" and "diagnostics" not in detail
                and isinstance(detail.get("checks"), Mapping) and check not in detail["checks"]):
            _read(out, detail, prefix, "checks.carry")
    if "detail.outcome_rule" in rule.source:
        _read(out, detail, prefix, "outcome_rule")
    for path in fields.split():
        if path.startswith("@"):
            _read(out, metrics, "", path[1:])
        else:
            _read(out, detail, prefix, path)
    return out
