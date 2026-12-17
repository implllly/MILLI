"""Daylight loggia for the garden scenes. Static architecture only, in mm."""

import math
from pathlib import Path

import bpy
import numpy as np
from artkit import SCENE, disc, linear, paint, put, slab
from interior import area
from mathutils import Vector


def _porcelain():
    """A lightly bush-hammered exterior tile. Shader distances below are metres."""
    mat = paint("balcony/stone", "C0BBAF", 0.72, ior=1.48)
    nodes = mat.node_tree.nodes
    link = mat.node_tree.links.new
    bs = nodes.get("Principled BSDF")
    pos = nodes.new("ShaderNodeNewGeometry").outputs["Position"]

    def field(size, detail):
        noise = nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = 1.0 / size
        noise.inputs["Roughness"].default_value = 0.61
        noise.inputs["Detail"].default_value = detail
        link(pos, noise.inputs["Vector"])
        return noise.outputs["Fac"]

    def tint(source, stops):
        node = nodes.new("ShaderNodeValToRGB")
        link(source, node.inputs["Fac"])
        ramp = node.color_ramp
        ramp.interpolation = "EASE"
        for i, (value, colour) in enumerate(stops):
            p = ramp.elements[i] if i < 2 else ramp.elements.new(value)
            p.position = value
            p.color = (*linear(colour), 1.0)
        return node.outputs["Color"]

    def mix(a, b, amount, mode="MULTIPLY"):
        node = nodes.new("ShaderNodeMixRGB")
        node.blend_type = mode
        node.inputs[0].default_value = amount
        link(a, node.inputs[1])
        link(b, node.inputs[2])
        return node.outputs[0]

    def relief(source, depth_mm, weight, parent=None):
        bump = nodes.new("ShaderNodeBump")
        bump.inputs["Distance"].default_value = depth_mm * 0.001
        bump.inputs["Strength"].default_value = weight
        link(source, bump.inputs["Height"])
        if parent is not None:
            link(parent, bump.inputs["Normal"])
        return bump.outputs["Normal"]

    # Use world coordinates so mineral deposits never repeat tile by tile.
    # A separate per-tile firing variation interrupts the pattern at each joint.
    air = field(0.133, 5.0)
    chips = field(0.0041, 2.5)
    sand = field(0.0012, 2.0)
    tone = tint(air, ((0.25, "AFAAA0"), (0.76, "D0CBC0"), (0.55, "C5C1B8")))
    chips_tint = tint(
        chips, ((0.23, "827367"), (0.78, "FFFFFF"), (0.32, "BDAF9C"), (0.40, "F0EFED"))
    )
    grain = tint(sand, ((0.24, "A9A29A"), (0.76, "FFFFFF"), (0.42, "E8E6DE")))
    variation = nodes.new("ShaderNodeObjectInfo").outputs["Random"]
    kiln = tint(variation, ((0.0, "EAE7E4"), (1.0, "FFFFFF")))
    albedo = mix(mix(mix(tone, chips_tint, 0.57), grain, 0.41), kiln, 0.68)
    link(albedo, bs.inputs["Base Color"])
    link(tint(chips, ((0.25, "F2F2F2"), (0.77, "B9B9B9"))), bs.inputs["Roughness"])
    normal = relief(chips, 0.18, 0.62)
    link(relief(sand, 0.071, 0.54, normal), bs.inputs["Normal"])
    return mat


def _floor():
    tile = _porcelain()
    paint("balcony/joint", "89857B", 0.88, grain=0.15, scale=0.74)
    # All tile faces coincide with the collision ground at z = 0. The
    # 2.4 mm joints are struck just below the rounded shoulders of each tile.
    slab(None, "balcony/joint", (166, 0, -9.7), (2140, 2420, 18))
    for row in range(-4, 4):
        for col in range(-3, 4):
            slab(
                None,
                tile,
                (346 + 300 * col, 173 + 300 * row, -5.0),
                (297.6, 297.6, 10.0),
                r=1.25,
                edge=0.61,
                n=3,
            )


def _boundary():
    paint("balcony/stucco", "E0DACC", 0.83, grain=0.37, scale=2.5)
    paint("balcony/powder", "454A49", 0.34, 0.47, grain=0.023, scale=0.32)
    paint("balcony/trim", "998F7E", 0.66, grain=0.22, scale=1.1)
    paint("balcony/gasket", "2C302E", 0.61)
    paint("balcony/bolt", "959894", 0.36, 0.76)
    slab(None, "balcony/stucco", (63, -1115, 1266), (2650, 180, 2700))
    slab(None, "balcony/trim", (60, -1017, 47), (2650, 16, 94), edge=1.2)
    slab(None, "balcony/stucco", (90, 0, 2550), (2360, 2400, 180))
    # Render the actual depth of the drain kerb, rail shoe and uprights.
    # The open outer edge leaves a view into the canopy below the balcony.
    slab(None, "balcony/stucco", (1230, 78, -73), (160, 2222, 262), edge=3.0)
    slab(None, "balcony/trim", (1228, 78, 70), (182, 2222, 24), edge=2.0)
    slab(None, "balcony/gasket", (1137, 78, 4), (6, 2222, 8), edge=1.0)
    for y in (-962, 18, 998):
        slab(None, "balcony/powder", (1216, y, 88), (97, 112, 12), edge=2.0)
        slab(None, "balcony/powder", (1216, y, 565), (45, 45, 948), edge=2.5)
        for dy in (-38.0, 38.0):
            for dx in (-35.0, 35.0):
                disc(None, "balcony/bolt", (1216 + dx, y + dy, 96), 6.2, 5.0, 0.5, n=6)
    for y0 in (-962, 18):
        for j in range(1, 9):
            slab(None, "balcony/powder", (1216, y0 + j * 980.0 / 9.0, 567), (18, 13, 923), edge=1.0)
    for z, sx, sz in ((119, 35, 24), (1033, 67, 36)):
        slab(None, "balcony/powder", (1216, 84, z), (sx, 2220, sz), edge=2.3)
    # Side reveal is outside the robot envelope. Its edge casts a broad
    # oblique shadow across one part of the floor.
    slab(None, "balcony/stucco", (51, 1178, 1200), (2110, 154, 2490), edge=4.0)
    slab(None, "balcony/trim", (55, 1094, 47), (2100, 14, 94), edge=1.2)


def _daylight(cfg):
    world = bpy.data.worlds.new("Open sky")
    SCENE.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    tree = world.node_tree
    outside = tree.nodes.new("ShaderNodeTexEnvironment")
    outside.image = bpy.data.images.load(str(Path(__file__).parent / "maps/flower_road_1k.hdr"))
    # The direct beam and skylight are sampled separately from the panorama.
    mix = tree.nodes.new("ShaderNodeMixRGB")
    mix.inputs[1].default_value = (0.69, 0.83, 1.0, 1.0)
    tree.links.new(tree.nodes.new("ShaderNodeLightPath").outputs["Is Camera Ray"], mix.inputs[0])
    tree.links.new(outside.outputs["Color"], mix.inputs[2])
    tree.links.new(mix.outputs[0], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = 0.64
    direct = bpy.data.lights.new("Sun through balcony", "SUN")
    direct.color = (1.0, 0.863, 0.676)
    direct.energy = 4.3
    direct.angle = math.radians(2.55)
    key = put(bpy.data.objects.new("Sun through balcony", direct), None)
    # Keep a fixed sky for every frame and all robot cameras in an episode.
    # The aperture shades the ground while leaving the working area in sunlight.
    rng = np.random.default_rng(int(cfg.get("seed", 0)))
    ray = Vector((-1.0, -rng.uniform(0.51, 0.68), -rng.uniform(1.41, 1.57)))
    key.rotation_euler = ray.to_track_quat("-Z", "Y").to_euler()
    area(
        "Sky at opening", (1310, -170, 1500), (440, 40, 204), 7.8, 1910.0, 1350.0, (0.77, 0.89, 1.0)
    )


def build(cfg):
    _floor()
    _boundary()
    _daylight(cfg)
