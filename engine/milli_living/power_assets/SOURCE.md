# Notebook power connector source audit

## Executable round input

The `life/laptop-power` task uses a **Reform 2** drawing, not the Framework
envelope. MNT Research's [open hardware tree at 73c5618](https://source.mnt.re/reform/reform/-/tree/73c561875a542665881ee8266c7242f327388084)
and [Reform handbook](https://mntre.com/documentation/reform-operator-handbook-3rd-edition.pdf)
identify the design. See the [port identification](https://community.mnt.re/t/what-is-the-charging-port/2658).
Adapted enclosure and panel geometry by MILLI is available under the same
[CC BY-SA 4.0](../../../docs/licenses/cc-by-sa-4.0.txt) as the mechanical drawings.
Electrical design files are CERN-OHL-S v2 and are not included. No marks are used.

* The production-case STEP assembly gives a 290 × 205.52 × 29 mm lower box,
  a 13.393 mm display shell and a 280.666 × 139.332 × 4 mm keyboard bezel.
  In the local coordinate convention the right edge is X = 0. The rear edge
  precedes the panel by 16.44 mm and the panel precedes the J1 centre by
  17.74 mm. The 18.9 × 124.281 mm plate is 1 mm thick. The J1 opening is
  9.599 × 11.685 mm. The round hole farther forward is audio.
* `reform2-bom/reform2-other-parts.csv` identifies the POM 25 mm ball, the
  display and the [Modulor Ø12.7 × 3.5 mm feet](https://www.modulor.de/bumper-selbstklebende-elastikpuffer-rund-transparent-h-3-5-mm-o-12-7-mm-200-stueck-st.html).
  Socket height = 3.5 + 1.18 + (11.685 − 10.922)/2 + 6.604 = 11.6655 mm.
  Centreing the plastic body in the cutout and the hinge angle are modelling choices.
* `reform2-motherboard.csv` names Switchcraft RAPC712X at J1. The PCB itself links
  `3d-models/SW3dPS-rapc722.STEP` with another suffix. Use the linked mechanical
  reference for the envelope, **not** as supplier certification of the exact part.
  The cylindrical bore radius is 3.175 mm, the pin radius is 0.9652 mm. The pin
  begins 0.762 mm behind the connector face. The model allows 8.255 mm plus the
  plate thickness. The spring travel, pad load and friction are estimates.
* [Niccolò Rigacci's public plug drawing](https://github.com/RigacciOrg/openscad-rpi-library/blob/1279e706cd88bc3f2df6918d7f005bfc0c60cdef/misc_parts.scad)
  (`coax_power_plug`, GPLv3) provides the two grip tapers Ø8 → 10 → 7 over
  10 + 18 mm and a Ø4 cable. We measured dimensions only. No SCAD code is bundled.
  Replace its nominal solid tip with a through-bored 5.5 × 2.1 × 11 mm
  sleeve per the [P1J drawing, p. 3](https://www.icomtechinc.com/images/product/manual/GST60A24-P1J.pdf#page=3).
  This is a compatible assembly, not a replica of any particular supplied cable.
* The cable continues over a side edge of the desk. Each 24 mm segment has
  two bending axes, with a smooth visible sheath passing through every joint.
  The length varies with the layout. Seeds 0 through 4095 yielded 21–39
  segments, or 504–936 mm. The end can hang under its own weight.
  No transformer or wall socket is simulated. The computer, lead and plug
  are free under gravity. The feet are part of the notebook. There are no
  rests, alignment forces, lead-end anchors, snap poses or electrical score.
  The LCD is dark. Keys and other ports are exterior detail. The single box
  for the keyboard is not a second keyboard manipulation task.

Run `bash milli python tools/check_barrel.py` in the simulation environment. It applies
a finite test load to the plug, releases it under gravity, checks lateral and
angular rejection and repeats without jaw contact to exclude false credit.
This test starts at the port and makes no assertion about robot reach or grasping.

### Source fingerprints

Relative to the tree above. Filenames ending in `.step` in the first three rows
are in `reform2-case-cnc/reform2-production-case-20201013/`.

| Original | SHA-256 |
| --- | --- |
| mntreform2-main-box-20201008.step | `17ba39bbcf97f378b7548463f815b018d890be7f3d8e547d58edf16d36731429` |
| mntreform2-screen-back-20201008.step | `4387b6fc646394c9f0c0d31c58e4831f1a333aa1ebdb6f3e23262942eb8a25eb` |
| mntreform2-screen-front-20201008.step | `a320d3ad218f7871889b5e8b4474f8778a2fe2bcaf24489e3006fd045a03ce09` |
| reform2-case-ports/ports-20d3-v2-laser.svg | `548703fa0087782a60f04d241787ddb2a0965a71d4be7ec7cd2099b885d52bd1` |
| reform2-motherboard-pcb/3d-models/SW3dPS-rapc722.STEP | `c756e447bc2baa3b224926445d2ff16620909e26888d00227f623403e04d1d82` |
| reform2-motherboard-pcb/reform2-motherboard.kicad_pcb | `7e2bd933de93a7f8a9d8048effd0fc0b89332b3f2a706de08fd049c53eb36941` |
| reform2-keyboard-pcb/reform2-keyboard.kicad_pcb | `b2606cfc6d90d53e51318a5854a7629c46f526a8a6d469f8841cc20c6825a009` |
| reform2-trackball-pcb/reform2-trackball.kicad_pcb | `309986e10b4b464ef7c73741d7ac6e95c6d260cacc48f658c02cca2b28a9e976` |

## Executable USB-C input

[Reform motherboard 3.0](https://shop.mntre.com/products/mnt-reform-motherboard-30)
uses USB-C PD in place of the earlier DC inlet. The case assembly, foot height,
keyboard and materials are shared. The side plate and both halves of the
connector are different. The casework follows the CC BY-SA 4.0 notice above.
This assembly is a mechanical compatibility experiment. It does not represent
the vendor's supplied power adapter or test power negotiation.

* The [R3 panel](https://source.mnt.re/reform/reform/-/blob/73c561875a542665881ee8266c7242f327388084/reform2-case-ports/ports-r3-v2-a.svg)
  measures 124.28072 × 18.6 mm. The 9.01 × 3.553 mm slot is centred
  18.19972 mm from its rear edge and 10.3095 mm above its lower edge.
  Retaining the 16.44 mm and 1.18 mm case offsets places it 34.63972 mm
  forward of the rear edge, 14.9895 mm above the desk with the feet.
  The 1 mm setback to the connector face is a placement assumption.
* [J12 on the v3 board](https://source.mnt.re/reform/reform/-/blob/73c561875a542665881ee8266c7242f327388084/reform2-motherboard30-pcb/reform2-motherboard30.kicad_pcb)
  references `3d-models/TYPE-C-31-M-12--3DModel-STEP-56544.STEP`.
  Measurements in its native axes give a mouth 8.34 × 2.56 mm inside,
  R0.95, wall 0.30 mm, front Z = 2.600, tongue Z = 1.820 and
  rear shoulder Z = −2.205 mm. The tongue's 6.39 × 0.60 core is
  0.70 mm thick across pads. The heel is 6.59 × 1.20 mm. A pair of
  rounded edges approximates the two 0.1 mm chamfers. No supplier STEP,
  PCB or schematic is republished.
* The open [Adafruit Industries 5978 drawing](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/5978%20USB-C%20Plug%20Breakout/5978%20USB-C%20Plug%20Breakout.step)
  ([MIT](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/LICENSE))
  supplies the plug section, 8.25 × 2.40 outside and 7.75 × 1.90 inside,
  R1.20 outer, 0.25 wall. No breakout board is used. Nominal 6.65 mm
  projection per the [USB-IF inspection table](https://www.usb.org/sites/default/files/USB_Type-C_Compliance_Document_rev_1_2.pdf#page=48).
* The new overmould is an independent parametric reconstruction from the
  dimensioned [Raspberry Pi 27 W drawing, p. 6](https://pip-assets.raspberrypi.com/categories/898-raspberry-pi-27w-usb-c-power-supply/documents/RP-008245-DS-1-27w-usb-c-power-supply-product-brief.pdf#page=6).
  Only nominal dimensions were used, 19 × 12 × 7 mm body with a 5 mm
  relief. The rounded ends, liner and two equivalent movable contact
  packs are approximations. The support height is half the actual grip
  thickness. The cable uses the same jointed sheath as the barrel task.
  Neither the grip drawing nor the USB-IF specification is claimed to have
  an open hardware licence. The open plug CAD establishes the mating section.
  The simulator uses a new compatible assembly, with no copied logos or artwork.
* `tools/check_usbc.py` measures insertion and retention of a pre-aligned cable
  under gravity. Full travel from the outer plate is 1 + 4.805 mm. The two
  spring contacts must remain compressed and the plug must stay seated after
  release. The 3.9 N probe limit, friction, spring rates, permitted error and
  dwell time are simulation settings. A measured electrical connection or
  real insertion force is outside the scope of this test.

| Original | SHA-256 |
| --- | --- |
| R3 SVG above | `173e623eeb9ef6490333692ffaa21a6bb2334daabd2b3da991e7ea0c1fbbc631` |
| R3 board | `949b2e9a12e0e7e60c731a4112738de533b8ac457d6c2c6371da8f5bd141389e` |
| J12 STEP | `7ba0eef38f40730d7e5f251b6a01b3631d17687cddd02d9d9422ea24207543ff` |
| Raspberry Pi RP-008245-DS-1 | `d5b4cc0d9724b7e917f29a76155d1f049802ed86e4d806990aee099ab91f66a9` |

## Reproducible mechanical evidence

* [Framework Laptop 13 CAD.stp](https://github.com/FrameworkComputer/Framework-Laptop-13/blob/9680262347b80efe2314673bf1f26eb955165fca/Framework%20Laptop%2013%20CAD.stp), Framework Computer Inc., [CC BY 4.0](https://github.com/FrameworkComputer/Framework-Laptop-13/blob/9680262347b80efe2314673bf1f26eb955165fca/LICENSE). The Classic assembly has 107 solids. In STEP axes Y is vertical. The measured expansion-card envelopes are 30 × 6.8 × 30 mm, centered at X ±133.315, Y −7.15, Z 42.8 or 83.4 mm. These are exterior envelopes. Their centers alone do not establish the receptacle datum or contact depths. Original SHA-256 `19778e9a7c8f229451922b42717647c7cf9f4a7ef05a09a36c368d4480127f31`.
* [Adafruit 5978 STEP](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/5978%20USB-C%20Plug%20Breakout/5978%20USB-C%20Plug%20Breakout.step), Adafruit Industries, [MIT repository](https://github.com/adafruit/Adafruit_CAD_Parts/tree/0be074c1c4855bdb660f1d18809d5897756d6f3c). The nose end face spans X 2.86–11.11 and Z 0.82–3.22 mm. The [actual part](https://www.adafruit.com/product/5978) is a bare plug breakout. Its PCB is unsuitable as the grasp surface of a charging cable. Original SHA-256 `3b02df4a75821a9fc4d926a50b21af70d455752270cc9764eefd0d40e09c3d40`.
* [Adafruit 6118 STEP](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/6118%20USB-C%20HDMI%20Extension%20Cable/6118%20USB-C%20HDMI%20Extension%20Cable.step), same repository. The STEP covers the panel end. It cannot establish the dimensions of the male charging cable overmould. SHA-256 `2d1d0ab6ee0e0374afe81ce7e5002bc64070a53b68a1b375012192704931a7df`.
* [KiCad USB4105 receiver](../../../THIRD_PARTY.md) from the existing industrial benchmark has a CAD envelope of 8.94 × 7.78 × 4.26 mm. The Framework card's bill of materials has not been matched to this part. No substitution was made.

Run `bash milli python tools/check_laptop_power.py` to check the local receiver mesh. To reproduce the two assembly measurements, provide the original pinned STEP files and install the optional OpenCascade Python bindings (`cadquery-ocp`) in a separate environment with NumPy.

```sh
python tools/check_laptop_power.py --laptop "Framework Laptop 13 CAD.stp" --breakout "5978 USB-C Plug Breakout.step"
```

## Layout restrictions

The [industrial socket fixture](../../usbbay/station.py) has a pallet, riser, clamps and supports. The [one-axis instrument](../../usbbay/coupon.py) removes gravity and drives a slide. Neither can be used for Everyday. Place the actual laptop feet and free cable directly in contact with the desk. Derive inlet height from the feet and chassis drawing. Vary the relative yaw, lead routing and side reach. Reject infeasible starts without adding supports or changing object scale. Validate retention after release under cable load, and keep mechanical seating separate from electrical charging.

The common placement sampler tests the swept projection of the open screen
against the combined home wrist ranges. A rejected combination is resampled
from the same distribution for every platform. `tools/check_power_layouts.py`
reconstructs 4,096 relaxed leads per design. The R2 trials exit the two sides
2,176 and 1,920 times respectively. The R3 counts are 2,174 and 1,922.
`tools/check_domestic.py --tasks laptop-power laptop-usbc --seeds 16 --arms ac piper dual_piper l5 panda tianji`
checks actual contact at reset and during the subsequent stationary episode.
The example cable pickups and their shallow-insertion controls are in
`tools/check_domestic_actions.py`.
