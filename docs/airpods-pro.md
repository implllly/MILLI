# Docking AirPods Pro and calibrating contact loads

[简体中文](airpods-pro.zh-CN.md) · [Replay with synchronized loads](https://milli-project.github.io/everyday/?lang=en#replay/earbuds/tianji/head) · [Robot cameras](https://milli-project.github.io/everyday/?lang=en#cameras/earbuds/ac/right_wrist/operation) · [Default parameters](media/everyday/airpods-profile.json)

**No physical force measurements are available.** `life/earbuds` models mechanical contact for the second-generation AirPods Pro and USB-C case. The default profile is an `unmeasured-prior`. Gauge sweeps can estimate effective insertion, extraction and hinge resistance. The model cannot establish tactile equivalence or electrical charging.

[![AC-One simulation. Grasp, seated earpieces and closed case.](media/everyday/airpods.webp)](https://milli-project.github.io/everyday/?lang=en#replay/earbuds/tianji/head)

## First run

Follow the [installation guide](everyday.md) and run these commands from the project root. Use fresh output paths. In Windows PowerShell replace `bash milli` with `.\milli.cmd`.

```bash
bash milli life contact runs/gauge
bash milli life demo earbuds runs/dock --arm ac --seed 4
bash milli audit runs/dock
bash milli life replay runs/dock runs/dock.mp4 --width 1024 --samples 20 --fps 25
```

The first command creates `simulation.svg`, `simulated.csv`, `template.csv`, `profile.json` and `report.json`. The second runs a physical example from the home posture. The gripper picks up each free body, releases it above the contacts, and finally pushes the lid along an arc. The third command integrates the saved actions again and checks the states, verdict and every load sample. Only the fourth command renders a movie.

The reference uses object poses, fingertip geometry and inverse kinematics to produce 50 Hz joint commands. A single arm handles both earpieces in turn. Dual arms split the work by side. No action phase attaches an earpiece to the target. Use [`life test`](everyday.md) for your own policy. Omitting its seed samples a fresh layout. Both single-arm cameras and all three dual-arm cameras retain occlusions. External views are exclusive to replay.

## What is modeled

| Part | Evidence and assumptions |
| --- | --- |
| Envelope and mass | [Apple specifications](https://support.apple.com/en-us/111834) give 5.3 g per earpiece, 30.9 × 21.8 × 24.0 mm and a 50.8 g empty case. The [case drawing](https://developer.apple.com/download/files/accessories/dimensional-drawings/magsafe-charging-case-usb-c-for-airpods-pro-2nd-generation.pdf) gives a 60.62 mm width, 45.21 mm height and nominal 115° opening. |
| Interior | [Teardown photographs](https://www.52audio.com/archives/176691.html) informed the terminal region, two lateral spring contacts per well, ear tips and recessed lid. The procedural geometry, internal dimensions, distribution of inertia and material properties are estimates. |
| Magnets | The [interaction model](../engine/milli_living/buds_load.py) derives axial attraction and radial correction from the same potential. Either earpiece can feel either well. Equal and opposite forces act at one common world point. The default axial table starts at 0.405 N at zero gap and decays to zero at 12 mm. This term is only the magnetic contribution. |
| Compliance | A spring-mounted ear tip compresses along the nozzle axis. The hinge has an angle-dependent torque, a dissipative branch and viscous drag. A six-axis compliant mount supports the case. Two cleaning rests initially support the earpieces. The model omits skin, continuum silicone deformation, finite-element magnetic fields and sound. |

Rendering, collision and the fixture use [shared cross sections](../engine/milli_living/buds_shape.py). Convex pieces surround open cavities. Copy the default JSON to change tab, friction, tip, mount or hinge parameters within [`LIMITS`](../engine/milli_living/buds_load.py). Compare scores only within the same task revision and profile.

## Recording physical sweeps

![Simulated gauge readings with full travel above and two near-contact regions and the hinge transition below.](media/everyday/airpods-forces.webp)

The [virtual fixture](../engine/milli_living/buds_bench.py) holds the case upright and prescribes the instrument axes and velocities. The other compliant joints and contacts remain active. The robot task has no instrument guides.

1. Fix the case upright. Tare the gauge and its tooling before attaching an earpiece. Retain earpiece weight in the readings. Move both stems vertically on their well axes, starting at 0 mm when seated. Hold the lid open for those sweeps. Remove both earpieces for the hinge test and use 0° when closed.
2. Record matched, constant-speed passes in both directions. **Positive means outward or opening on both traversals.** A gauge that restrains magnetic pull during insertion can still read positive. Convert force on the lid to signed torque about the hinge using the instantaneous perpendicular moment arm. One newton acting at one millimeter gives one mN·m.
3. Copy the [CSV template](https://milli-project.github.io/everyday/contact/template.csv). Replace `replace-me` with one run identifier. Use `instrument` as the source for real samples. You can keep just one component and its return pass. Remove unmeasured rows entirely. Use a new file and identifier for each independent repeat.
4. Exclude reversals, acceleration and loading against hard stops. Use positive speed magnitudes, signed loads and strictly monotone coordinates in acquisition order, decreasing on the return pass. Use one speed per instrument per file.

| `part` | `direction` | Columns to fill | Required span and speeds |
| --- | --- | --- | --- |
| `L` or `R` | `pull` and `insert` | `speed_mm_s`, `gap_mm`, `gauge_N` | 0.06–12 mm, default 10 mm/s, range 2–50 mm/s |
| `lid` | `open` and `close` | `speed_deg_s`, `angle_deg`, `gauge_mNm` | 0.5–114.5°, default 60°/s, range 10–180°/s |

Leave the other three numeric fields blank. Aim for intervals of at most 0.08 mm through the first millimeter and 0.4 mm thereafter, and at most 2° for the lid. Interpolation is piecewise linear. Values at zero gap or angle are extrapolated from nearby samples. They cannot establish true breakaway peaks.

```bash
bash milli life contact runs/identified --fit run-A.csv --validate run-B.csv
bash milli life demo earbuds runs/identified-dock --arm ac --seed 4 --contact-profile runs/identified/profile.json
bash milli audit runs/identified-dock
```

Omit `--validate` if you have only one run. To add a second component, use `life contact NEW --profile OLD/profile.json --fit part.csv`. To check an existing profile use `--profile` and `--validate`. The `--mm-s` and `--deg-s` flags set the output simulation speeds. Fitting and comparison use the speeds recorded in each input.

The solver subtracts modeled gravity, tab contact, existing viscous drag and passive inertia before jointly fitting a conservative curve and a nonnegative dissipative term to both passes. Attraction must decay monotonically. Unmeasured components retain their input parameters. A single speed cannot uniquely identify friction, magnetism and damping. The result describes effective resistance on the specified path. Validate off-axis motion, wear, deformation and other velocities separately.

Compare `training_before`, `training_after` and `validation` in `report.json`. Each branch reports mean absolute error, root mean squared error and signed differences in peak load and work, predicted minus recorded. Check the samples and predicted curves in `validation.svg`. Reusing a run identifier or an identical pair of samples under a new name for the same part is rejected. The software cannot authenticate instruments or guarantee true independence. Use `synthetic` for simulated samples. These produce a `synthetic-fit` profile.

## Task checks and logs

- Both pads of one gripper must contact the same earpiece for at least 8 ms, with a lift over 8 mm from its initial position.
- Each earpiece must align with its own well within 0.65 mm radially, 0.24 mm vertically, 4° of tilt and 12° of yaw. Each of four tabs must travel over 0.025 mm and sustain over 0.005 N of normal load against its matching metal terminal.
- Absolute angle must be below 1.5° and hinge speed below 0.04 rad/s. Pads must release both earpieces and the lid. Every tool center must be over 85 mm from the case origin. The combined condition must hold for 150 ms.
- [Load guards](../engine/milli_living/buds_load.py) check every integrated step from the first action. A summed finger normal load of 56 N, direct robot load on the case of 20 N, absolute robot hinge torque of 90 mN·m, mount travel of 2 mm or rotation of 0.074 rad on any axis disqualifies the episode. These benchmark limits discourage forcing an assembly. They are unrelated to product damage ratings.

`forces.npz` contains 50 evaluator-only columns at 2 kHz. Each row records an interval's start time and its solved loads. Robot force components use case axes. Tab forces are positive normal loads. A negative `lid_robot_mNm` closes the lid. The chart retains the signed extremum of greatest magnitude in each 20 ms window, with angles sampled at the beginning. Its contact curve takes the lower simultaneous load of each pair of tabs before grouping by time. The video runs at 25 fps. For subframe peaks, inspect the original samples.

```python
import numpy as np

with np.load("runs/dock/forces.npz", allow_pickle=False) as f:
    x = f["samples"]
    columns = list(f["columns"])
    torque = x[:, columns.index("lid_robot_mNm")]
    i = np.argmax(abs(torque))
    print(x[i, 0], torque[i])  # s, mN·m
```

For Python use `milli_sim.environment("life/earbuds", arm="ac", contact_profile=cfg)` with a decoded JSON object. The layout and replay bind the mechanical drawing to the profile. The evaluator can inspect `env.contact_trace()`. These channels are excluded from RGB policy inputs. For older earbud recordings use [rc.1](https://github.com/milli-project/MILLI/tree/v1.3.0-rc.1). The current task revision is `ap2-usbc-1`.

[Example results](media/everyday/evidence.json) report one layout-aware reference run per platform at seed 4. [Additional checks](media/everyday/airpods-checks.json) include the open-lid failure and AC-One at seed 51. Use `--fault swapped` to swap the wells or `--fault open` to leave the lid open. Run `bash milli python tools/check_contact.py` to check force direction, input rejection, synthetic recovery at a different speed, and observation isolation.
