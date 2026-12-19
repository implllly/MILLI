"""Physical outcomes for the 63-task scorecard.

Binary acceptance uses the original measurement owner. A terminal witness
(e.g. a pull on an RJ45 latch) can contribute to that same functional result
without inventing a new capability or counting a process diagnostic.
"""
from .dimensions import AXES

# Task, dimension and terminal evidence. Each observation is counted once.
_TERMINAL = (
    ("rj45", "locking", "released pull"),
    ("usb-a usb-c", "locking", "released"),
    ("m3-insert", "insertion", "withdrawn"),
    ("m3-drive m3-cycle", "locking", "drive.key_removed"),
    ("m3-loosen m3-cycle", "loosening", "undo.key_removed"),
    ("m3-return m3-cycle", "mounting", "store.free"),
    ("icsp", "mounting", "release"),
    ("ffc", "locking", "release stable"),
    ("m2", "mounting", "released steady"),
    ("din-rail", "locking", "withdraw settled"),
    ("terminal", "locking", "released settled"),
    ("terminal-release", "loosening", "return_seat return_still"),
    ("bearing-lock bearing-seat circlip", "mounting", "stable"),
    ("bearing-lock circlip", "locking", "release_ring settled"),
    ("seal seal-offset seal-transfer", "mounting", "unassisted duration quiet"),
    ("lens-preload lens-seat", "mounting", "glass_quiet free settled"),
    ("wire-pull wire-clips wire-ordered", "mounting", "retreat free_time settled"),
    ("slide-cycle slide-seat slide-guide", "mounting", "let_go"),
    ("gauge-inspect gauge-seat", "mounting", "let_go"),
    ("lens binder zipper lint-filter shirt-button zip-bag bottle", "locking", "released stable_s"),
    ("earbuds", "insertion", "lid_closed released stable_s"),
    ("stapler", "insertion", "open_deg released stable_s"),
    ("mac-mag mac-usb p52 x230 jotter jotter-change", "insertion", "released hold_s"),
    ("cabinet cabinet-stocked chest chest-stocked", "loosening", "open_hold_s"),
    ("pods", "locking", "released"),
    ("laptop-usbc laptop-power refill change-refill", "insertion", "released stable_s"),
    ("keycap", "mounting", "grounded released stable_s"),
    ("remote", "mounting", "on_desk released stable_s"),
    ("ear-tip", "locking", "withdrawn stable_s"),
    ("door-key lockbox", "loosening", "stable_s"),
    ("yellow-leaf", "loosening", "held_s"),
)
TERMINAL = {(task, key): axis for tasks, axis, keys in _TERMINAL
            for task in tasks.split() for key in keys.split()}


def score_axis(task, key, group):
    if group in AXES:
        return group
    if group in ("quality", "verification"):
        return TERMINAL.get((task, key))
    return None


# A quiet, aligned or released part can be present at reset. Credit such
# observations only alongside evidence of a change to the corresponding part.
# These dependencies never use grip continuity, a first attempt or a safety flag.
_STAGE = (
    ("usb-c usb-a", "stationary", "retained depth contacts"),
    ("usb-c usb-a", "alignment", "depth contacts retained"),
    ("icsp", "tilt flush stable supported", "through_all"),
    ("m3-insert", "half.part_still half.no_full_insertion transport.unsupported_by_gripper",
     "transport.engaged half.maintained"),
    ("m3-drive m3-cycle", "transport.unsupported_by_gripper", "transport.engaged drive.tool_drive"),
    ("m3-drive m3-cycle", "drive.angle drive.tilt drive.drift drive.starts_near_target",
     "drive.tool_engaged drive.tool_drive drive.pitch"),
    ("m3-loosen m3-cycle", "undo.angle undo.tilt undo.drift undo.starts_near_target",
     "undo.tool_engaged undo.tool_drive undo.pitch"),
    ("m3-return m3-cycle", "store.upright store.steady_key store.steady_bolt",
     "store.transfer store.location store.stored_key"),
    ("m2", "alignment", "depth contacts support"),
    ("terminal terminal-release", "correct_port", "seat"),
    ("bearing-lock", "upper_travel", "proof"),
    ("seal seal-transfer seal-offset", "gravity", "transfer"),
    ("seal seal-offset", "winding", "transfer snap"),
    ("lens-preload lens-seat", "face_up glass_balance", "seated_without_drive final_seat"),
    ("wire-pull wire-ordered wire-clips", "arc_order", "routed all_housed terminal"),
    ("slide-extract", "clear_of_source", "extracted lifted still_holding"),
    ("slide-cycle slide-seat slide-guide", "aligned", "arrival supported"),
    ("gauge-inspect gauge-seat", "settled", "primary both_locators three_rests"),
    ("lens", "height_mm lateral_mm tilt_deg", "lifted inserted"),
    ("zipper", "slider_mm", "inserted n_closed"),
)
EVIDENCE = {(task, key): tuple(events.split()) for tasks, keys, events in _STAGE
            for task in tasks.split() for key in keys.split()}
