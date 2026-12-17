# Sources and redistribution notices

The [MIT license](LICENSE) applies to MILLI's original code, documentation and original example data. Upstream models, derived meshes, textures and configuration files keep their respective terms. This file is part of the distribution. Trademark names identify simulated hardware. No manufacturer approval is implied.

## Robot models

* **AC-One.** [ARX Robotics AC one model](https://github.com/ARXroboticsX/ARX_Model/tree/a45e8dbb4b1844ae7aef62d16182e5f1724da6d3/AC%20one/URDF), archive `AC one.7z`, SHA-256 `d238e12107afbef5d0eca4cc36d1bf37ffdcef27e27a28a5fd30f35265e53ea0`. The [original package manifest](engine/assets/acone/upstream/package.xml) declares BSD. We retain the URDF and 17 STL files as distributed. The base color split, simplified visual meshes, calibrated cameras, gripper finishes and XML workcell models are simulation adaptations. The original ARX model rights remain with their authors.
* **X5.** [ARX_X5](https://github.com/ARXroboticsX/ARX_X5/tree/af89ed29de721ccbbc65be2024b02ec0eb6e3aec/bimanual/models/X5-2025) by ARXrobotics. The SDK reference URDF used here differs in the first joint's lower bound. [BSD 3-Clause notice](engine/assets/acone/LICENSE-X5).
* **PiPER, L5, Panda.** Selected XML and mesh files come from [MuJoCo Menagerie at 526cc49](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26). Keep each accompanying license and attribution. See [AgileX PiPER](engine/references/menagerie/agilex_piper/LICENSE) (MIT), [ARX L5](engine/references/menagerie/arx_l5/LICENSE) (BSD-3-Clause) and [Franka Emika Panda](engine/references/menagerie/franka_emika_panda/LICENSE) (Apache-2.0). MILLI applies its task-specific drives and mounts at runtime.

## Cameras and geometry

* PiPER and Panda use rigid wrist transforms derived from the [RoboTwin camera convention](https://github.com/RoboTwin-Platform/RoboTwin/tree/11702113eb0ef07d57222e2de88770d020b925c5). [Numerical calibration and hashes](engine/bench/wrist_calibration.json) are bundled. The original scene archive is unnecessary. The Panda alternate mount follows [ManiSkill](https://github.com/mani-skill/ManiSkill), with source identification in [panda_sensor.py](engine/ethernet/panda_sensor.py).
* The two tessellated connector meshes under `engine/experiments/h235/` derive from the KiCad 3D library contributors' [USB models](https://gitlab.com/kicad/libraries/kicad-packages3D/-/tree/master/Connector_USB.3dshapes). The original files are `USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step` and `USB_A_Molex_67643_Horizontal.step`. The adaptations contain vertex coordinates, face indices and shape IDs. See the [KiCad library terms and exception](docs/licenses/KICAD_LICENSE.md) and [CC BY-SA 4.0](docs/licenses/cc-by-sa-4.0.txt).
* Board features and surface layers in `engine/experiments/tht/` are adapted for simulation from the [Arduino UNO Rev3](https://docs.arduino.cc/hardware/uno-rev3/) EAGLE board by Arduino and its contributors. The [extraction source](engine/throughhole/eagle.py) records the original Rev3e board digest. MILLI changes orientation, silkscreen, appearance and collision primitives. We distribute these adaptations under [CC BY-SA 4.0](docs/licenses/cc-by-sa-4.0.txt). Get the original electronics design from Arduino. See [Arduino hardware licensing](https://support.arduino.cc/hc/en-us/articles/4415094490770-Licensing-for-products-based-on-Arduino).

The registered PiPER, L5 and Panda fingertip vertices in `engine/toolspace/finger_hulls_v1.json` derive from the corresponding Menagerie meshes above. Keep each model's license and attribution.

## MILLI Everyday

* **AirPods Pro 2 (USB-C).** This independent simulation uses original procedural geometry. Apple and AirPods Pro are trademarks of Apple Inc. Dimensions and mass reference [Apple specifications](https://support.apple.com/en-us/111834) and the [accessory drawing](https://developer.apple.com/download/files/accessories/dimensional-drawings/magsafe-charging-case-usb-c-for-airpods-pro-2nd-generation.pdf). A [teardown](https://www.52audio.com/archives/176691.html) informed the mechanical layout. No Apple CAD, drawings, photographs, textures or measured force curves are distributed. See [assumptions](docs/airpods-pro.md).
* **Dual PiPER** combines two instances of the Menagerie AgileX PiPER model and a common simulated camera mast. Keep the PiPER MIT notice above. The cameras on each wrist use the RoboTwin transforms with a wider simulated field of view. The Panda mount uses an additional fixed wedge. See [camera parameters](docs/everyday.md#robots-and-cameras).
* **Tianji / Gento Robotics Marvin Pro M6-696, gripper version.** The [vendor model](https://docs.gentorobotics.ai/resources/downloads/) is optional. The distribution includes [an importer](engine/milli_living/marvin.py), with an expected archive SHA-256 of `d877cfdfb4020331f0d75ef9d1afb8415682b14e9ef833ba958a599af742b4e7`. The importer downloads the file only when this robot is constructed. No vendor URDF or mesh for this robot is included. Obtain the model from its author under the applicable terms. MILLI adjusts peripheral inertias, drives and optical axes for simulation.
* **Material maps and light.** The [asset digests](engine/milli_living/maps/digest.txt) cover selected maps from Poly Haven, available under [CC0](https://polyhaven.com/license). The sources are [Wood Table 001](https://polyhaven.com/a/wood_table_001), [Studio Small 09](https://polyhaven.com/a/studio_small_09), [Fabric Pattern 07](https://polyhaven.com/a/fabric_pattern_07), [Leather White](https://polyhaven.com/a/leather_white), [Plywood](https://polyhaven.com/a/plywood) and [Denim Fabric](https://polyhaven.com/a/denim_fabric).
* **Photography desk print.** Ansel Adams, [*The Tetons and the Snake River*](https://commons.wikimedia.org/wiki/File:Adams_The_Tetons_and_the_Snake_River.jpg), U.S. National Archives via Wikimedia Commons, public domain. The print is part of the background. The workcell images are simulator renders.
* The procedural workpieces and room models are original simulation assets. Rendered lettering uses DejaVu Sans Mono under the font notice below.

## Native runtime dependencies

The source ZIP does not bundle a Python runtime, CAD application or binary renderer. Installed dependencies keep their own terms.

* [MuJoCo 3.16.0](https://github.com/google-deepmind/mujoco/releases/tag/3.16.0) by Google DeepMind and contributors. The separately distributed Intel Mac wheel is built by MILLI from the universal macOS SDK and [upstream Python source](https://pypi.org/project/mujoco/3.16.0/#files). The wheel includes the upstream license and third-party notices in its dist-info directory. Retain the [Apache 2.0 license](https://github.com/google-deepmind/mujoco/blob/3.16.0/LICENSE) and third-party notices supplied with the software.
* [Blender](https://www.blender.org/about/license/) and Cycles run in a separate process. The standard installer uses [bpy 4.5.3](https://pypi.org/project/bpy/4.5.3/). On Linux ARM64, the installer can use a local executable or retrieve [Ubuntu Blender packages](https://packages.ubuntu.com/noble/blender). Their package metadata and notices remain under the local runtime.
* Linux ARM64 uses the CPU libraries of [Open Image Denoise](https://www.openimagedenoise.org/) 2.4.1 from [conda-forge](https://anaconda.org/conda-forge/openimagedenoise). The unmodified downloaded archive includes its notices. Keep the license files when distributing the runtime.

## Font

The cable jacket uses the unmodified [DejaVu Sans Mono](https://dejavu-fonts.github.io/) typeface.
The [Bitstream Vera permission notice](engine/fonts/LICENSE-DejaVu.txt) is included with the font.

## Everyday household extension

The [drawing and measurement ledger](docs/everyday-extension.zh-CN.md) links each task to its sources, dimensions and estimated features. The repository license does not replace third-party licenses.

* [MNT Reform enclosure and panel adaptations](engine/milli_living/power_assets/SOURCE.md) and the [DrLex box, key and latch adaptations](engine/milli_living/lock_assets/SOURCE.md) carry [CC BY-SA 4.0](docs/licenses/cc-by-sa-4.0.txt). The box record also identifies its precursors and the upstream 3.0 notice.
* [OpenEarable housing](engine/milli_living/ear_assets/SOURCE.md) includes the [MIT notice](engine/milli_living/ear_assets/LICENSE.txt). The [bottle finish](engine/milli_living/bottle_assets/README.md) follows the BOSL2 drawing with its [BSD notice](engine/milli_living/bottle_assets/LICENSE).
* Innerscene's PET shell and [remote keypad geometry](engine/milli_living/remote_assets/SOURCE.md) are CC0. The [planter](engine/milli_living/leaf_assets/POT.md) includes its source notice. The [pothos](engine/milli_living/leaf_assets/SOURCE.md) uses published measurements and procedural leaves.
* [American Walnut Veneer and Oak Veneer 05](engine/milli_living/furniture_assets/sources.json) by Jenelle van Heerden and [Flower Road](https://polyhaven.com/a/flower_road) are from Poly Haven under [CC0](https://polyhaven.com/license). The material manifest records the scan dimensions, file URLs and hashes.
* Additional dimension and adaptation records accompany the [keycap](engine/milli_living/keycap_assets/sources.md), [refill](engine/milli_living/refill_assets/SOURCE.md), [cupboard](engine/milli_living/cabinet_assets/SOURCE.md), [shirt](engine/milli_living/shirt_assets/SOURCE.md) and [bag seal](engine/milli_living/zip_assets/SOURCE.md).
