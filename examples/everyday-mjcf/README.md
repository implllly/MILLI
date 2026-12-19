# Everyday MJCF examples

Open a model in MuJoCo 3.16.0 or load it with Python. Each product folder is portable. Keep its `shapes/` directory beside the XML files. The examples contain movable parts, contact geometry and a support surface. They use no robot, controller, external plugins or network resources.

| Model | MJCF | Variant |
| --- | --- | --- |
| MacBook Pro 14, MagSafe 3 | [mac-mag](mac-mag/table.xml) | |
| MacBook Pro 14, USB-C | [mac-usb](mac-usb/table.xml) | |
| ThinkPad P52, Slim Tip | [p52](p52/table.xml) | |
| ThinkPad X230, barrel plug | [x230](x230/table.xml) | |
| Parker Jotter, G2 refill | [jotter](jotter/table.xml) | |
| Cabinet and key | [cabinet](cabinet/table.xml) | [Stocked](cabinet/stocked.xml) |
| Chest and key | [chest](chest/table.xml) | [Stocked](chest/stocked.xml) |
| AirPods Pro 2 ear tip | [pods](pods/table.xml) | |

From the checkout root, with only the MuJoCo Python package installed, try

```python
import mujoco

model = mujoco.MjModel.from_xml_path("examples/everyday-mjcf/cabinet/stocked.xml")
data = mujoco.MjData(model)
mujoco.mj_step(model, data, nstep=100)
print(data.time, data.ncon)
```

The XML uses metres and radians. Part drawings and review reports use millimetres where specified. The initial poses use seed 17, before the gravity settling interval. For a different layout, install MILLI and choose a new output directory.

```sh
bash milli life models
bash milli life models chest runs/inspection --seed 37 --contents
bash milli python tools/everyday_mjcf.py
bash milli python tools/everyday_mjcf.py --build runs/standalone
bash milli python tools/check_product_models.py --seeds 17 37 93
```

The single-model export produces `table.xml`, `shapes/` and `review.json`. The batch builder groups both furniture variants under one folder to share their meshes. It refuses to write over an existing directory. On Windows, use `.\milli.cmd` in place of `bash milli`.

The `mac-mag` XML contains the contact surfaces. To include the [MagSafe 3 field](../../docs/magsafe.md), step the scene through the Everyday environment or call `MagSafe3(model).step` as shown in the field notes. A standalone MJCF viewer only simulates the mechanical drawing.

Use the [Everyday tasks](../../docs/everyday-extension.md) for policy evaluation. Parts here are parametric reconstructions with estimated physical parameters. They do not certify electrical behavior, magnetic retention, real key compatibility or measured insertion forces. See the [drawings and assumptions](../../docs/products.zh-CN.md), [furniture notes](../../docs/furniture.zh-CN.md) and [household engineering examples](../../docs/everyday-expansion.zh-CN.md).

Wood textures are derived from Jenelle van Heerden’s CC0 American Walnut Veneer and Oak Veneer 05 scans on Poly Haven. [Sources and hashes](../../engine/milli_living/furniture_assets/sources.json) are included. The optional analysis tools use manifold3d for intersection tests, Numba for wireframes, OCP for source CAD rechecks, PyArrow for the refill source record and the separate MILLI RGB environment for Blender renders.
