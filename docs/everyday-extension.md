# Everyday extension

[原始图纸、重建尺寸和中文说明](everyday-extension.zh-CN.md) · [Original six tasks and policy interface](everyday.md)

The extension exposes 24 additional tasks on `ac`, `dual_piper`, `tianji`, `piper`, `l5` and `panda`. All 30 Everyday tasks share the [unified scorecard](evaluation.md#unified-five-capability-evaluation) with 33 industrial tasks. Use `life expansion` for the new IDs and both instruction languages. `life list` retains the original six. For 13 household tasks, `life prototypes` lists privileged engineering examples and negative controls. Use `life demo` to run them. Their plans use the initial scene geometry and are excluded from policy results.

## Standalone models

[Ten ready-to-load MJCF scenes](../examples/everyday-mjcf/README.md) include eight products and two stocked furniture variants. They run in MuJoCo without a robot. To inspect the family names or export a new placement, run

```sh
bash milli life models
bash milli life models cabinet runs/cabinet --seed 37 --contents
bash milli life prototypes --seed 4
bash milli life demo yellow-leaf runs/leaf
bash milli life audit runs/leaf
```

## Run a check

Use the installed MILLI environment and a fresh output directory per command. On Windows replace `bash milli` with `.\milli.cmd`.

```sh
bash milli life expansion
bash milli life views yellow-leaf runs/plant --arm ac --seed 4
bash milli life test mac-usb runs/usb --arm piper --seed 17 --hz 50 --observation proprio --agent hold --frames 2 --raw-only
bash milli life audit runs/usb
bash milli python tools/check_life.py --include-expansion --arm piper --seed 0
```

The stationary `hold` agent checks the pipeline and should fail the task. For an evaluation supply your [agent](everyday.md#evaluate-a-policy) and remove the two-frame limit. The programmatic API takes the full ID.

```python
import milli_sim

with milli_sim.environment("life/keycap", arm="piper", observation="proprio",
                           command="joint", language="en", hz=50) as (case, env):
    observation, info = env.reset(seed=1)
    print(observation["instruction"])
```

## Task families

| IDs after `life/` | Main check |
| --- | --- |
| `mac-mag`, `mac-usb`, `p52`, `x230` | Grip and lift the loose plug. Align and seat the connector, then leave it unsupported. |
| `jotter`, `jotter-change` | Seat a refill in an already open barrel. The exchange also requires withdrawing and setting aside the spent refill. |
| `cabinet`, `cabinet-stocked`, `chest`, `chest-stocked` | Lift and seat the key. Turn the cylinder at least 80° and hold the door or lid at ≥40° for 0.30 s. Each loose item must stay at least partly inside and clear of the desk throughout. |
| `pods` | Engage both ear-tip tabs. Hold the bud, lifting the attached tip >6 mm without external contact for 0.24 s. |
| `laptop-usbc`, `laptop-power` | Plug in the two MNT Reform revisions with their respective connectors. |
| `keycap`, `remote`, `ear-tip` | Fit a keycap and check rebound, install two AA cells, or attach a tip to an OpenEarable enclosure. |
| `refill`, `change-refill` | Insert or exchange the straight refill in a second barrel design. |
| `door-key`, `lockbox` | Operate the twin-bolt door or the flexible catch on a hinged lockbox. |
| `shirt-button`, `zip-bag`, `bottle` | Button a shirt, close a 17-section seal, or engage and tighten a threaded cap. |
| `yellow-leaf` | Detach the yellow pothos leaf without pulling off healthy leaves or tipping the planter. |

## Interpretation

Every manipulated assembly has a free root. The planter stands on a balcony floor, and the twin-bolt cupboard stands in an entryway. Cables settle under gravity. The tall tabletop cabinet sampler excludes starting positions within the shared wrist envelope. Internal hinges, springs, latches and plant joints stay inside each object. Background furniture is decorative.

Physics runs at 2 kHz. Plugs and refills must remain seated for 0.24 s after release, measured at control boundaries. For key and ear-tip tasks the first qualifying measurement starts the timer at zero. The evaluator measures at 2 ms actuator intervals and at control boundaries, checks interruptions every 0.5 ms and terminates on a control boundary. See the [acceptance windows](evaluation.md#contact-repeat-visits-and-dwell-times). The [MagSafe 3 field](magsafe.md) adds position-dependent forces and torques to both bodies, with eight integration steps per 0.5 ms interval near the connector. Forces and contacts are evaluated on each refined step. The control clock and release gate stay unchanged. Electrical and charging behavior are outside the task.

Mounted RGB and `life views` require the renderer. Cycles uses the visual meshes. The MuJoCo fallback for product tasks displays contact solids. For full visual output after a nonvisual run, use `--video-renderer cycles` with the rendering environment installed. Evaluate with `proprio`, `rgb` or `rgb_proprio` for nonprivileged observations. The `state` mode includes ground truth.

The [source ledger](everyday-extension.zh-CN.md) distinguishes open drawings, public product dimensions and estimated features. Branded reconstructions are approximations. Contact stiffness, forces and tolerances require physical calibration. See [asset credits](../THIRD_PARTY.md) for licenses and modifications.
