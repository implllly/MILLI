# Blank 1U keycap installation study

The assembly combines three open designs. The public MIMKB build used Outemu switches and Cherry-profile keycaps. This study substitutes an MX cross and blank KeyV2 DSA row-3 caps. No claim is made that the public build used this particular combination. No third-party mesh or generator code is included.

## Dimensional references

* [MIMKB-83 original build and parts list](https://github.com/mimnix/mimkb-83/tree/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f), mimnix, GPL-3.0. [FreeCAD drawing and project mesh exports](https://github.com/mimnix/mimkb-83/tree/b3caa0b2120fb7ba820a438e0f6c3706ac9c9b9f/model/body). Project the 14 mm plate holes onto the top plane of the two ISO top halves. Recover row centres at 19.05 mm pitch and recenter on the joint bounding box. Round the regular rows to nominal pitch. The 318.782 × 140.425 mm envelope uses the extremes of the supplied meshes. Bottom shell depth is 10 mm, plate level is approximately 4 mm above the joint. The printed case, obscured switches and installed caps use reduced contact envelopes. The body rests on the desk and can translate, rotate and tip. There is no support pad or lock to the world.
* [KeyV2 source](https://github.com/rsheldiii/KeyV2/tree/b76fc920fd0e466265f8e3f5042eebeec2396ea8/src), rsheldiii and contributors, GPL-3.0. The DSA row-3 dimensions give 18.24 mm base, 12.24 mm top and 8.1 mm height. The configured 3 mm wall reduction is shared by both walls. Nominal 1 mm crown thickness, 4 mm socket depth, split cherry stem, outer slop 0.35 mm and inner slop **0.50 mm**. This custom inner slop allows the larger horizontal cross in the selected STEP to enter. The nominal vertical bar has about 0.033 mm of interference at the central slit. The stepped mouth approximates the 0.4 × 0.5 mm bevel. The camera mesh rounds the skirt corners, dishes the top, and adds illustrative legends to the installed keys. The loose replacement is a blank and accepts either half-turn orientation. Collision keeps a stepped taper.
* [MX PCB switch STEP](https://github.com/ConstantinoSchillebeeckx/cherry-mx-switch/blob/faa0924ff4f1477f390a99956e143c1a055426a5/switch.step), copyright 2017 Constantino Schillebeeckx, MIT. The open model is a simplified community drawing. Inspect solid 8 in its local XZ plane. Cross extents are 4.50 × 1.15 mm and 1.35 × 4.50 mm. The step between Y = 6.3082 and 9.9282 mm is 3.62 mm, above a 7.20 × 5.56 mm shoulder. Height above the housing joint is 5.565 mm.

## Source file SHA-256

Hashes refer to upstream bytes, with LF for the OpenSCAD files.

| Source | Path | SHA-256 |
|---|---|---|
| MIMKB | model/body/Mimboard.FCStd | f4936a9ef8b4a55d08d12ee5a5d2445822574d8f8bd7ad462a3ff0529e5e358c |
| MIMKB | model/body/STL/Top_left_iso.stl | 0163f674c2703d5a0827db95741b3854d231be6dabe04c2790643fd531b258ab |
| MIMKB | model/body/STL/Top_right_iso.stl | 96ec8d59f7d28f10dcdcaf8eef87c53c5203486d53f38e160a33b2f09b417478 |
| MIMKB | model/body/STL/Bottom_left.stl | 4aea21093e6b0bc58dad27615255a6a978a7d7b96a22ff217d5c5eb39e18e499 |
| MIMKB | model/body/STL/Bottom_right.stl | 03f7d3cefb87a3d0c88eb4109f0d935ed89acc1122cc4bdb23d885a287dc6b78 |
| KeyV2 | src/key_profiles/dsa.scad | f464b7e99aa3c9407c1a7d930ee2df193f3646d271f8a72f3a738745cff55d47 |
| KeyV2 | src/settings.scad | 69b91388f760d5b2fd45ef353b0950d8c127c0322163f8a7820c8a674ff2fd5b |
| KeyV2 | src/stems/cherry.scad | fb73ffe5db99a94a53d8f50f9c50eccdc5846b1cf49fc22456382fa19e85372a |
| KeyV2 | src/functions.scad | eaf722e0aa66b32ced25380b19323508181df3af05f0c6326e6e33d0cfb5b81a |
| MX | switch.step | 700ee38946c61af4b575afbdbbf3c6b964d19fd1ed14da898c40971494e90d31 |

## Validation limits

Switch preload, flex stiffness, loss, friction, mass, inertia, allowed misalignment, actuation and dwell thresholds are simulation hypotheses awaiting physical measurement. The socket cheeks are independently spring-loaded relative to the cap. There are no inter-object springs. Seating requires material contact and alignment, with actual depressed travel under hand contact followed by release and spring return. The score does not certify electrical continuity, extraction force, fit of a production switch, or a stabilised long key.

Run `bash milli python tools/check_keycap.py` for layout, contact and unloaded/loaded checks. The test applies loads to an isolated sample outside the task. It does not establish policy success.

## Probe results and scope

On Grus, MuJoCo 3.16, seed 13, a 0.9 N simulated load followed by a 0.2 s linear unload gave a 4.013 mm peak stroke on the aligned sample. The switch returned to rest with the cap still seated and each cheek displaced by about 0.016 mm. At 4 mm lateral offset the switch still moved by 2.402 mm but the gauge rejected the fit. Neither isolated sample earns task success, since no robot handled a cap. An abrupt force removal in an earlier, softer socket model partially ejected the cap. High-speed release and pull-off require further testing. The simulated travel and flex are not measurements of a physical keyboard.

This revision samples 66 positions across six rows. It deliberately excludes long keys and their stabilizers. Other installed caps are passive pieces on the board; the benchmark cannot score electrical input or unintended neighbouring keypresses. Initial visibility and the ability to insert a cap between neighbours must be evaluated for each robot.
