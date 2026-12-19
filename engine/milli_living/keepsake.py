"""Walnut ring box. Lock origin is the aperture centre, +X into the case."""

from . import keeper
from .joinery import WOOD, bored, casket_hinge, flat_head, inset, key_panel, timber
from .modelkit import rot, turn


def _rim_inlay(k, body, at, w, d, z, label):
    # Narrow paired lines, inlaid only on the top. They have no stopping or
    # guiding function in the opening/closing direction.
    inset(k, body, label + " dark ground", [at, 0, z], d, w, 1.47, 0.048, 4.8, "walnut_end")
    inset(
        k,
        body,
        label + " maple line",
        [at, 0, z + 0.021],
        d - 1.04,
        w - 1.04,
        0.51,
        0.028,
        4.28,
        "maple_string",
    )


def _lining(k, x0, z0, lip):
    body = "lock"
    x = (x0 + 172.78) * 0.5
    length = 172.78 - x0
    z = z0 + 1.89
    # A padded lining covers the seams at the rebated bottom. The small
    # compartment and its roll insert are part of the box, below the cam path.
    timber(
        k,
        body,
        "tray lining",
        [x, 0, z],
        [length, 235.43, 3.78],
        "oat_suede",
        r=2.32,
        bevel=1.57,
        mu=0.78,
    )
    floor = z + 1.89
    inset(
        k,
        body,
        "welt at base",
        [x, 0, floor - 0.07],
        length - 2.37,
        233.1,
        0.97,
        0.52,
        2.67,
        "suede_welt",
    )
    for i, (p, dim) in enumerate(
        [
            ([x, 34.56, floor + 12.0], [length - 0.21, 4.32, 24]),
            ([85.4, 77.22, floor + 12.0], [4.8, 80.97, 24]),
        ]
    ):
        timber(k, body, f"tray divider {i}", p, dim, "walnut", r=0.79, bevel=0.58)
    for n in range(6):
        cx = 94.97 + 13.89 * n
        center = [cx, 77.04, floor + 7.01]
        # A slight crown and eased ends distinguish separate velvet rolls.
        stock = turn(
            [
                (-40.15, 5.27),
                (-39.97, 5.99),
                (-39.28, 6.76),
                (-38.42, 6.87),
                (-32.0, 6.91),
                (0.0, 6.93),
                (32.0, 6.91),
                (38.42, 6.87),
                (39.28, 6.76),
                (39.97, 5.99),
                (40.15, 5.27),
            ],
            40,
        )
        k.part(body, "ring bolster " + str(n), "oat_suede", stock, center, rot("z", 90), WOOD)
        k.cylinder(body, "roll " + str(n), center, 6.92, 80.0, rot("z", 90), WOOD, 0.812)
    # The underside of the lid stays clear of the offset keeper. No rigid
    # layer closes the opening between moving and stationary hardware.
    panel_x = 102.05
    timber(
        k,
        "lid",
        "inside lid pad",
        [panel_x, 0, lip - 1.12],
        [123.8, 221.4, 2.24],
        "oat_suede",
        r=4.2,
        bevel=0.95,
        mu=0.72,
    )
    for j in [0, 1]:
        inset(
            k,
            "lid",
            "inside welt " + str(j),
            [panel_x, 0, lip - 2.22],
            118.2 - j * 2.05,
            215.8 - j * 2.05,
            0.46,
            0.18,
            3.2 - j,
            "suede_welt" if j == 0 else "oat_thread",
        )


def furnish(k):
    D, W, H = 184.0, 258.0, 108.0
    h = 47.84
    bottom = -h
    top = H - h
    lip = top - keeper.LID_GAP
    fixed = "lock"
    # Same blank above and below the saw kerf. The vertical surfaces share
    # the unfolded cutting coordinates used by the Cycles/GLB materials.
    fx = 2.172
    thick = 11.07
    mid = (fx + D) * 0.5
    width = W * 0.5
    base_top = bottom + 3.75
    rim = lip - 0.59
    ch = rim - base_top
    z = base_top + ch / 2
    radius = k.dims["shell_diameter"] * 0.5 + 0.287
    key_panel(k, "casket front", 0, z, W, ch, fx, thick, "walnut", radius, taper=1.0)
    # Rebate the rear rail for the two upper edges of the butt hinges.
    pivot_x = D + 2.26
    pivot_z = lip - 1.12
    rear = pivot_z - 1.12
    for i in [-1, 1]:
        tag = "casket side " + str(i)
        p = [mid, i * (width - thick / 2), z]
        shape = bored(D - fx, ch, thick, [], edge=1.34, bevel=0.53, taper=1.0)
        k.part(fixed, tag, "walnut", shape, p, rot("z", -90 * i), WOOD)
        k.box(fixed, tag, p, [D - fx - 2 * thick, thick, ch], zone=WOOD)
    k.part(
        fixed,
        "casket back",
        "walnut",
        bored(W, rear - base_top, thick, [], edge=1.25, bevel=0.53, taper=1.0),
        [D - thick / 2, 0, (rear + base_top) / 2],
        rot("z", 180),
        WOOD,
    )
    k.box(
        fixed,
        "back",
        [D - thick / 2, 0, (rear + base_top) / 2],
        [thick, W, rear - base_top],
        zone=WOOD,
    )
    for j, (a, b) in enumerate([(-117.85, -90.17), (-56.83, 56.83), (90.17, 117.85)]):
        timber(
            k,
            fixed,
            "back shoulder " + str(j),
            [D - thick / 2, (a + b) / 2, (rim + rear) * 0.5],
            [thick, b - a, rim - rear],
            "walnut",
            r=0.32,
            bevel=0.19,
        )
    # The narrow bottom remains part of the shell and directly rests on the table.
    timber(
        k,
        fixed,
        "rebated sole",
        [mid, 0, bottom + 1.875],
        [D - fx - 3.1, W - 3.1, 3.75],
        "walnut_end",
        r=1.4,
        bevel=0.79,
    )
    timber(
        k,
        fixed,
        "bottom field",
        [mid, 0, base_top + 2.28],
        [D - fx - 2 * thick - 0.18, W - 2 * thick - 0.18, 4.56],
        "walnut",
        r=0.54,
        bevel=0.15,
    )
    # The shallow rebate just above the joint makes the tilt of the cover legible.
    timber(
        k,
        "lid",
        "cover land",
        [mid, 0, lip + 0.75],
        [D - fx - 0.93, W - 0.93, 1.5],
        "walnut_end",
        r=1.25,
        bevel=0.29,
    )
    length = D - fx
    cap_depth = top - lip - 1.5
    timber(
        k,
        "lid",
        "matched cover",
        [mid, 0, top - cap_depth * 0.5],
        [length, W, cap_depth],
        "walnut",
        r=2.15,
        bevel=1.36,
    )
    _rim_inlay(k, "lid", mid, W - 24.8, length - 24.8, top - 0.011, "cover")
    # Small stop-ended corner keys align the mitres. Each contrasts along
    # both exposed faces of the joint, not across the inside or the latch.
    for s in [-1, 1]:
        for side in [-1, 1]:
            for level in [base_top + 13.5, rim - 14.6]:
                tag = f"spline {s} {side} {level}"
                px = mid + (length / 2 - 4.45) * side
                py = (W / 2 - 4.45) * s
                timber(
                    k,
                    fixed,
                    tag + " a",
                    [mid + side * (length / 2 - 0.07), py, level],
                    [0.152, 6.36, 1.52],
                    "maple_string",
                    r=0.05,
                    bevel=0.03,
                    contact=False,
                )
                timber(
                    k,
                    fixed,
                    tag + " b",
                    [px, (W / 2 - 0.07) * s, level],
                    [6.36, 0.152, 1.52],
                    "maple_string",
                    r=0.05,
                    bevel=0.03,
                    contact=False,
                )
    for i in [-1, 1]:
        casket_hinge(k, pivot_x, pivot_z, 73.5 * i, i)
    _lining(k, fx + thick + 0.14, base_top + 4.56, lip)
    keeper.cam(k, k.dims["shoulder"] + 1.43, top)
    for side in [-1, 1]:
        flat_head(
            k,
            "lid",
            "keeper fastener " + str(side),
            [28.08, 26 + 3.31 * side, lip - 1.66],
            rot("y", 90),
            0.61,
            side * 61,
        )
    k.dims.update(
        interior_mm=([fx + thick, thick - width, base_top + 4.56 + 3.78], [D - thick, width - thick, rim]),
        lock_height=h,
        lock_offset=0.0,
        furniture=(D, W, H),
        hinge_at=[pivot_x, 0, pivot_z],
        shell_stock=thick,
        case_kerf=0.59,
        hinge_width=33.0,
        lining="brushed fabric",
        wood="American walnut veneer",
        wood_reference="Foster 1910, fig. 149 (adapted)",
    )
