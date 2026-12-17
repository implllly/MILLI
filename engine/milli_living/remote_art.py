"""A face-down handheld IR remote with its snap-back removed. Units mm."""

from math import cos, pi, sin

import numpy as np
from artkit import (
    bead,
    disc,
    frame,
    group,
    lathe,
    mesh,
    paint,
    perforate,
    rounded,
    screw,
    slab,
    tube,
    typeface,
    wire,
)
from remote_keys import KEYPAD

AX = (0, 90, 0)
SPRINGS = []


def cell(b):
    lathe(
        b,
        "aa nickel",
        (0, 0, 0),
        [
            (0, -25.2),
            (4.69, -25.2),
            (5.11, -25.05),
            (6.25, -25.05),
            (6.71, -24.84),
            (7.0, -24.6),
            (7.0, 23.31),
            (6.59, 23.92),
            (2.7, 23.92),
            (2.7, 25.0),
            (2.49, 25.2),
            (0, 25.2),
        ],
        0.043,
        AX,
        n=96,
    )
    tube(b, "aa ink", (-5.14, 0, 0), 6.94, 7.15, 39.95, 0.044, AX)
    tube(b, "aa amber", (19.26, 0, 0), 6.94, 7.15, 8.85, 0.044, AX)
    tube(b, "aa cream", (14.96, 0, 0), 7.12, 7.173, 0.38, 0.026, AX)
    tube(b, "aa seal", (23.98, 0, 0), 2.69, 5.92, 0.26, 0.036, AX)
    bead(b, "aa nickel", (-25.073, 0, 0), 5.69, 0.123, AX)
    for a in (0, 120, 240):
        p = group(b, "Ink on jacket", (0.0, 0.0, 0.0), (a, 0.0, 0.0))
        typeface(p, "ALKALINE", "aa cream", (-8.11, 0.0, 7.16), 3.78, weight=0.046)
        typeface(p, "AA", "aa cream", (7.5, 0.0, 7.17), 4.78, weight=0.088)
        # Very small printing follows the circumference of the body.
        q = group(p, "Legend", (0.0, 0.0, 0.0), (25, 0, 0))
        typeface(q, "LR6    1.5 V    +    AA", "aa cream", (-3.4, 0.0, 7.17), 1.63)
        slab(p, "aa cream", (-21.35, 0.0, 7.17), (2.56, 0.52, 0.028), 0.065)
        for t in (0, 90):
            slab(p, "aa ink", (19.34, 0.0, 7.17), (3.22, 0.65, 0.031), 0.063, 0.0, (0, 0, t))


def battery_bay(p):
    slab(p, "remote tray", (0, 0, 0.1), (59.5, 32.9, 0.2), 1.35, 0.04)
    for sign in (-1, 1):
        lab = str(sign)
        y = -sign * 7.25
        slab(p, "remote tray", (sign * 28.755, 0, 7.5), (2.0, 32.92, 15.0), 0.57, 0.13)
        slab(p, "remote tray", (0, sign * 15.48, 3.875), (55.51, 1.96, 7.75), 0.34, 0.19)
        for x in (-18.34, 18.34):
            slab(p, "remote tray", (x, sign * 15.48, 10.229), (6.927, 1.96, 4.96), 0.57, 0.24)
        slab(p, "aa nickel", (sign * 27.73, y, 6.585), (0.099, 7.25, 10.829), 0.04, 0.02)
        disc(p, "aa nickel", (-sign * 27.63, y, 7.25), 5.8, 0.25, 0.073, AX)
        terminal = frame("spring" + lab)
        disc(terminal, "aa nickel", (-sign * 0.125, 0, 0), 1.933, 0.25, 0.062, AX)
        winding = wire(p, "aa nickel", [(0.0, 0.0, 0.0)] * 97, 0.242, soft=False, segments=3)
        SPRINGS.append((winding, sign))
        typeface(
            p, "1.5 V     AA", "remote stamp", (0.0, y, 0.24), 3.11, (0, 0, 0 if sign > 0 else 180)
        )
        for polarity in (-1, 1):
            x = sign * polarity * 13.72
            slab(p, "remote stamp", (x, y, 0.24), (4.7, 0.81, 0.037), 0.25)
            if polarity > 0:
                slab(p, "remote stamp", (x, y, 0.24), (0.81, 4.7, 0.037), 0.25)
    slab(p, "remote tray", (0.0, 0.0, 0.82), (55.0, 0.6, 1.37), 0.17, 0.13)


def update(poses):
    from mathutils import Quaternion, Vector

    xyz, q = poses["pack"]
    for winding, sign in SPRINGS:
        endpoint = Vector(poses["spring" + str(sign)][0])
        tip = 1000 * (Quaternion(q).inverted() @ (endpoint - Vector(xyz)))
        for j, point in enumerate(winding.data.splines[0].points):
            f = j / 96.0
            a = 8 * pi * f
            radius = 5.22 - 3.53 * f
            x = -sign * 27.55 * (1.0 - f) + tip.x * f
            point.co = (
                x * 0.001,
                (tip.y + radius * cos(a)) * 0.001,
                (tip.z + radius * sin(a)) * 0.001,
                1.0,
            )


def build():
    SPRINGS.clear()
    for k, col, r, m in [
        ("remote body", "35383b", 0.41, 0.09),
        ("remote rim", "222427", 0.49, 0.08),
        ("remote tray", "15191d", 0.51, 0.0),
        ("remote pad", "1f2023", 0.68, 0.0),
        ("remote power", "ad302b", 0.54, 0.0),
        ("remote green", "278660", 0.5, 0.0),
        ("remote gold", "deae4b", 0.51, 0.0),
        ("remote blue", "3f6b9a", 0.51, 0.0),
        ("remote stamp", "a5a6a2", 0.44, 0.11),
        ("aa seal", "191b1b", 0.58, 0.03),
        ("aa nickel", "c6c4bd", 0.238, 0.95),
        ("aa amber", "df873e", 0.28, 0.52),
        ("aa ink", "182c41", 0.253, 0.41),
        ("aa cream", "faf3da", 0.39, 0.08),
    ]:
        paint(
            k,
            col,
            r,
            m,
            grain=0.027 if m < 0.1 else 0.009,
            scale=0.105,
            coat=0.16 if k.startswith("aa") else 0.027,
        )
    paint("remote IR", "341012", 0.147, 0.27, coat=0.52)
    p = frame("pack")
    slab(p, "remote body", (44.0, 0.0, -0.91), (175.0, 46.0, 2.18), 6.0, 0.74)
    outline = rounded(44.0, 0.0, 175.0, 46.0, 6.0, 12)
    opening = rounded(0.0, 0.0, 59.84, 33.24, 1.1)
    perforate(p, "remote rim", (0.0, 0.0, 0.92), outline, [opening], 1.62, 0.21)
    perforate(p, "remote body", (0.0, 0.0, 8.39), outline, [opening], 13.19, 1.15)
    for x in (-36.1, 122.0):
        for y in (-15.3, 15.3):
            screw(p, (x, y, 15.0), 1.55, "remote rim", angle=x + y)
    for j in range(6):
        slab(p, "remote rim", (50.0, (j - 2.5) * 3.51, 15.0), (4.3, 1.05, 0.26), 0.49, 0.11)
    typeface(p, "IR    •    2 × AA", "remote stamp", (85.0, 0.0, 15.025), 3.07, (0, 0, 90))
    with np.load(KEYPAD, allow_pickle=False) as parts:
        colors = {
            "Power key": "power",
            "IR window": "IR",
            **{
                f"Colour key {i + 1}": tone
                for i, tone in enumerate(("power", "green", "gold", "blue"))
            },
        }
        for key in parts.files:
            if key.endswith("_v"):
                label = key[:-2]
                mesh(
                    p,
                    "remote " + colors.get(label, "pad"),
                    parts[key],
                    parts[label + "_f"],
                    smooth=37.0,
                )
    battery_bay(p)
    for i in (1, 2):
        cell(frame(f"aa{i}"))
