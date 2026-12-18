# Handheld IR remote and replaceable AA cells

`life/remote` starts with a face-down handset, a previously opened battery compartment
and two loose cells. The case, rubber keys and spring tray form a single
mobile assembly. The task covers installation of both cells. It omits
lid removal and replacement, the IR board, wiring and electrical tests.

## Assembly and design basis

* [Innerscene TV remote control, CC0](https://www.innerscene.com/tools/library/3d-parts/tv-remote-control-generic-rubber-key-pad-300c0333).
  [Download the original GLB](https://www.innerscene.com/api/library/tv-remote-control-generic-rubber-key-pad-300c0333/download),
  SHA-256 `de58901776cd9443667cbf8ed612ad7bcca1879fa118f1a2484d31edc534199d`.
  The measured shell spans 175 × 46 × 17 mm. With window and keys the dimensions
  are 175.5 × 46 × 21 mm. In `handheld-aa-v3` the key mat, 35 individual keys,
  direction ring and IR window use the original CC0 mesh (`keypad.npz`). Their
  physical contact proxies use source bounding dimensions. The OK key projects
  4.0 mm beyond the case face, the two rockers 3.8 mm and the digit keys 3.2 mm.
  The source coordinates in mm map as (x, y, z) → (z+44, −x, 15−y).
  The shell is rebuilt with an opening and tray 44 mm aft of centre.
  The plate and cell drawings below supply the mating geometry. This is an
  open assembly study, with no claim that this exact remote ships with that holder.
  The keypad faces the table and is part of the physical support geometry.

* Adafruit's [TV-B-Gone remote parts list](https://learn.adafruit.com/tv-b-gone-kit/parts-list) lists the Keystone 2463. The [build guide](https://learn.adafruit.com/tv-b-gone-kit?view=all) includes actual installation of both AA cells. [Keystone's product family](https://www.keyelco.com/category.cfm/AA-Battery-Holders/AA-Battery-Holders-PC-Wire-Lead/id/1211) and [catalog p. 28](https://beta.keyelco.com/userAssets/file/M65p28-29.pdf) group the PC-pin 2462 and wire-lead 2463 as connection variants. This verifies an actual application, without implying a unit sales count.
* The pack uses the open [KiCad 2462 STEP](https://gitlab.com/kicad/libraries/kicad-packages3D/-/blob/master/Battery.3dshapes/BatteryHolder_Keystone_2462_2xAA.step), copyright 2019 kicad StepUp, [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/) with electronic design exception in its header. SHA-256 `52e8cb5e9ca07bfbab030a0d0b4387271c09b69bc9c59f0c59553292a4fc6b68`. The adapted holder geometry is offered under CC BY-SA 4.0. Pins are omitted to represent the wire variant. No upstream STEP file is bundled.
* [FreeCAD-library AA STEP and source](https://github.com/FreeCAD/FreeCAD-library/tree/abe9eaf5243196137c68b25dda740b30dae6a423/Electrical%20Parts/Batteries), [Simon Rozman](https://github.com/FreeCAD/FreeCAD-library/commit/04e210daaeea67b7d6a3a01de34864f0ad15ab1d), [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/) per [asset license](https://github.com/FreeCAD/FreeCAD-library/blob/abe9eaf5243196137c68b25dda740b30dae6a423/LICENSE-Assets). SHA-256 of `battery-AA.step` is `e49eabc231fd8680fe47537e532748a621bcca6c2425825a6d7ca5953d0af305`. The collision profile removes small bevels and splits the jacket into two colors for orientation.

## Mapping and validation

All distances below are mm. Extracted solid and face bounds with OpenCascade. The first holder solid spans X −2.585 to 56.925, Y −23.955 to 8.965 and Z 0.1 to 15.1 above the PC pins. The local origin moves to (27.17, −7.495, 0.1). End walls are 2 thick. Positive plates are at X −0.535 and 54.875 in the source. Spring-end geometry includes the outer 11.60 base circle and the inner contact disk of diameter 3.866 (Y −16.678 to −12.812). The simplified model retains just the base and contact faces. The curved cradles are approximated by a flat-bottom tray with end walls, side walls and edge tabs. The AA's full length is 50.4, jacket diameter 14.3, positive terminal radius 2.7 and negative end radius 4.75.

The KiCad spring is shown collapsed. Its 6.5 free projection, 4.5 stroke, 145 N/m rate and damping are engineering assumptions. With a 55.46 clear span and 50.4 cell, nominal seated compression is 1.44. Mass, inertia, friction, colors, contact compliance and score tolerances also need calibration. This task tests mechanical contact only and makes no electrical, service life or retention-force claim.

`bash milli python tools/check_remote.py` checks unsupported free-body resets, a preloaded positive contact sample, and a reversed-cell control. Even an initially correct assembly must score zero without both cells having been lifted by the robot.

## Reproducible extraction

Download the above handset GLB and the [bottle GLB](../bottle_assets/README.md).
Run from the root using Python and NumPy. The tool verifies both SHA-256 values
before writing the two local mesh archives. It retains source scale in mm.

```sh
python tools/prepare_household.py remote.glb bottle.glb build/household
```
