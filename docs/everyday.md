# MILLI Everyday

[简体中文](everyday.zh-CN.md) · [Watch six replays](https://milli-project.github.io/everyday/?lang=en#replay/lens/piper/head) · [Inspect the cameras on Dual PiPER](https://milli-project.github.io/everyday/?lang=en#cameras/zipper/dual_piper/head) · [Read each verdict](https://milli-project.github.io/everyday/?lang=en#records/zipper/panda/head) · [24 optional tasks](everyday-extension.md)

Did the lock pin extend after the lens turned? Did both earbuds sit straight, even if the charging contacts moved? Are the bottom pin and the teeth still engaged after the gripper lets go of the zipper? These tasks test how a mechanism moves, the order of contact and what stays in place after release.

[![Six simulated assemblies. Clockwise from top left, camera lens, earbuds, six-ring binder, lint filter, zipper and stapler.](media/everyday/workcells.webp)](https://milli-project.github.io/everyday/?lang=en#replay/lens/piper/head)

All 30 Everyday tasks use the same robot interface and [evaluation](evaluation.md#unified-five-capability-evaluation) as the [33 industrial tasks](tasks.md). The 13 Everyday embodiments support 390 task and robot combinations.

This preview replaces the earbud task with AirPods Pro 2 (USB-C). Its scores are not directly comparable to the previous drawing. See [bidirectional curves, CSV templates and fitting](airpods-pro.md). Default contact loads are simulated estimates.

## Collision evidence and strict success

All 30 Everyday tasks check the settled initial state, every 0.5 ms physics step and each command endpoint. The report records task completion in `task_complete`. Both `success` and `strict` require task completion and `geometry.valid`. Violations persist until reset even if the episode continues for diagnosis.

- Non-adjacent links and same-arm cameras can make contact. Welded parts, adjacent joints, Tianji's Link5–Link7 bearing envelopes and AC's interleaved finger racks have structural exclusions. Opposing pads may close against each other. A normal force above 10⁻⁶ N in any other active internal robot contact fails the geometry check.
- Robot contact penetration and visible fingertip vertex penetration into finite horizontal supports each have a 1 mm simulation tolerance. Scene rules still handle part-to-part contact during assembly.
- `geometry.mesh` independently checks the robot's visual triangles at reset and at least 50 times per second, including command endpoints. It uses actual poses. Crossings between non-adjacent robot parts, including pairs excluded by the physics solver, fail. Welded parts, direct joint neighbours and opposing pads are skipped. Robot penetration into a closed scene part beyond 1 mm or a transverse crossing of an open surface also fails. Scene geometry comes from registered CAD surfaces where available and compiled meshes or primitives elsewhere. Render-only decoration and motion between mesh samples are outside this check.
- A zero mesh depth means no over-limit depth was recorded. Check `hits` and `open_crossings` for intersections without a depth. After changing a PiPER or L5 palm mesh, rebuild the seven convex sections for each palm with `python -m tools.build_palm_guards` and rerun the integrity tests.
- `geometry` records substep counts, peak depths and loads, part pairs and the first violation. The v2 `motion_safe` check requires complete evidence. A missing legacy geometry record leaves this check `UNKNOWN`. Peak normal loads are diagnostic measurements and carry no hardware safety certification.

Replay joint commands and recapture states after a contact model update. The player verifies the model digest. Historical recordings and illustrations retain their original model versions.

## Run one task

Use this source checkout for all 13 [standalone MJCF models](../assets/robots/). Keep the [HDF5 reference snapshots](../engine/milli_robots/models/) in place for validation. The [v1.3.0 package](https://github.com/milli-project/MILLI/releases/tag/v1.3.0) supports the Everyday commands with its original robot assets. Install [uv](https://docs.astral.sh/uv/), extract to a writable location and start in the folder containing the installer. Use a fresh output directory for each run.

**Linux and macOS** · See the [platform guide](platforms.md) for compiler requirements.

```bash
bash install.sh
bash milli life list
bash milli life demo lens runs/lens --arm piper --seed 4 --record
bash milli audit runs/lens
bash milli life replay runs/lens runs/lens.png --frame -1
bash milli life views zipper runs/eyes --arm dual_piper --seed 4
```

**Windows x64** · The preview `windows-x64.zip` includes 28 native libraries. A Git checkout needs the [Visual Studio C++ build tools](windows.md).

```powershell
.\install.cmd
.\milli.cmd life list
.\milli.cmd life demo lens runs\lens --arm piper --seed 4 --record
.\milli.cmd audit runs\lens
.\milli.cmd life replay runs\lens runs\lens.png --frame -1
.\milli.cmd life views zipper runs\eyes --arm dual_piper --seed 4
```

Read `runs/lens/report.json` for the measured conditions and verdict, then open the final frame in `runs/lens.png`. The `runs/eyes` directory contains three PNGs from the robot at reset and `interface.json`. The `demo` command starts at home. It uses known object poses, inverse kinematics and 50 Hz joint targets as an engineering example. It requests proprioception by default. The `--record` option records the selected observation profile. Add `--observation rgb_proprio` for onboard images throughout the run.

To skip rendering, install with `--physics-only` and omit the image and video commands. The full installer runs Blender Cycles in a separate process on CPU. For exact audits, stay on the original machine and software build. Hardware and renderer changes can affect the trajectory or pixels.

## Physical checks

Each reset samples positions and orientations within task-specific ranges. The hands start empty. A reference plan can be infeasible or fail in contact. The table lists key conditions and the minimum time they must hold together. Follow each task link for its complete logic.

| Task | What the evaluator checks | Budget / dwell | `--fault` |
|---|---|---|---|
| [lens](../engine/milli_living/photo.py) | Grip and lift, index the three lugs, seat the lens, turn to about 47°, extend the lock pin by over 0.82 mm, release and let it settle | 20 s / 150 ms | `misindex`, `unlocked` |
| [earbuds](../engine/milli_living/buds.py) AirPods Pro | Both wells engaged, radial error < 0.65 mm, each tab over 0.005 N and 0.025 mm, lid shut, hands clear and [pose and load guards](airpods-pro.md) satisfied | 22 s / 150 ms | `swapped`, `open` |
| [binder](../engine/milli_living/desk.py) | Lift the divider by the clip, thread all six holes with the rings open, close the rings and withdraw with all posts still engaged | 23 s / 160 ms | `skew`, `open` |
| [stapler](../engine/milli_living/stapler.py) | Load a strip with the cover open, engage the follower, feed to the stop, close to within 1.2° and withdraw | 20 s / 150 ms | `edge`, `open` |
| [zipper](../engine/milli_living/zipper.py) | Seat the pin before drawing the slider at least 129 mm, engage all 18 moving teeth and retain the pin after release | 23 s / 180 ms | `unseated` |
| [lint-filter](../engine/milli_living/laundry.py) | Engage both feet first, depress the latch by over 0.43 mm and let it return, then withdraw with all corner heights within 0.35 mm | 20 s / 150 ms | `miss` |

```bash
bash milli life demo zipper runs/miss --arm ac --seed 4 --fault unseated
bash milli life audit runs/miss
```

Expect `physics: true` and `success: false`. The replay agrees with the recording, and the pin missed the box. Negative controls change the commands and use the same collision model and evaluator.

## Robots and cameras

| `--arm` | Platform | `joint` dimensions | RGB keys |
|---|---|---:|---|
| `piper` | AgileX PiPER | 7 | `head`, `wrist` |
| `l5` | ARX L5 | 7 | `head`, `wrist` |
| `panda` | Franka Panda | 8 | `head`, `wrist` |
| `ac` | ARX AC-One | 14 | `head`, `left_wrist`, `right_wrist` |
| `dual_piper` | Two AgileX PiPER arms sharing a head mast | 14 | `head`, `left_wrist`, `right_wrist` |
| `tianji` | Tianji Marvin Pro M6-696, gripper version | 16 | `head`, `left_wrist`, `right_wrist` |
| `ur5e` | UR5e + Robotiq 2F-85 | 7 | `head`, `wrist` |
| `widowx` | WidowX 250S | 7 | `head`, `wrist` |
| `kinova_gen3` | Kinova Gen3 + Robotiq 2F-85 | 8 | `head`, `wrist` |
| `aloha2` | ALOHA 2 | 14 | `head`, `left_wrist`, `right_wrist` |
| `dual_ur5e` | Dual UR5e + Robotiq 2F-85 | 14 | `head`, `left_wrist`, `right_wrist` |
| `yumi` | ABB YuMi IRB 14000 | 16 | `head`, `left_wrist`, `right_wrist` |
| `dual_panda` | Dual Franka Panda | 16 | `head`, `left_wrist`, `right_wrist` |

The seven entries after `tianji` are registered for Everyday only. Integration tests check the control interface. Reachability and task success depend on the robot, layout and actions. ALOHA 2 exposes the overhead camera and both wrists. The three Robotiq configurations approximate the linkage with parallel slides driven by the jaw opening command. See the [model notes](../engine/milli_robots/ASSETS.zh-CN.md) for the geometry and camera assumptions.

Dual-arm actions concatenate the left and right blocks. Both wrist images remain available when only one arm moves. All images correspond to the same simulation time. The head is fixed to the base or a mast and each wrist camera moves with its own link. A wrist may face away from the object at home. Only `life replay` can use an external viewpoint, after the episode.

[![Dual PiPER viewing the same lens at reset (top) and at 4.78 seconds (bottom). Head, left wrist and right wrist, from left to right.](media/everyday/dual-piper.webp)](https://milli-project.github.io/everyday/?lang=en#cameras/lens/dual_piper/left_wrist/operation)

**Dual PiPER** · From left to right, head, left wrist and right wrist. The top row is the reset observation. The bottom row is rendered from the recorded simulator state at 4.78 s. Switch between **Home** and **In motion** in the gallery to compare the same camera at both instants. Occlusions remain visible.

- Each MJCF model includes the camera housings and their collision shapes. AC-One uses D405 wrist cameras. PiPER and Dual PiPER use the RoboTwin wrist transform with a 67° vertical field of view. Panda uses a fixed −26° bracket and a 64° vertical field of view. L5 uses a center crop of its native wrist image.
- The [Tianji model](../assets/robots/tianji/) runs offline after installation. Camera centers follow the CAD housings. The simulated head has a 55° vertical field of view. Each wrist camera has a fixed 18° optical offset and a 77° vertical field of view. Some peripheral inertias, optical settings and servo gains are estimates.
- `env.interface().calibration["cameras"]` lists dimensions, `fx fy cx cy`, parent links and camera-to-link transforms. Camera axes are X right, Y up and −Z forward. These are simulation parameters. Measure the actual installation before comparing to a physical robot.

## Evaluate a policy

```bash
bash milli life test binder runs/probe --arm panda --agent hold_policy:make --plugins examples --frames 2 --record
bash milli life audit runs/probe --with-images
bash milli python examples/everyday.py --arm dual_piper --task zipper --rgb
```

The first line runs a two-step stationary check. Replace `hold_policy:make` with your `module:factory` and omit `--frames` for a full budget. The factory receives `env.interface()` and returns a callable, an object with `act` or a policy and skill dictionary. See the [action chunk and skill examples](../examples/hold_policy.py). Only load trusted plugins. In-process Python has no security sandbox.

```python
from milli_sim import environment

def evaluate(make_policy, seed=None):
    with environment("life/earbuds", arm="tianji", observation="rgb_proprio",
                     command="joint", hz=20) as (case, env):
        obs, _ = env.reset(seed=seed)
        policy = make_policy(env.interface())
        while True:
            obs, reward, done, timeout, _ = env.step(policy(obs))
            if done or timeout:
                return env.report()
```

- Omit `--seed` for a fresh draw with `test` or `views`. Use `reset(seed=n)` to repeat a draw on the same version, task and robot. The engineering `demo` defaults to seed 4. Use one worker process per environment. Resolve file paths before entering the context.
- `rgb` gives the instruction, clock, exposure time and mounted views. `rgb_proprio` adds robot state and targets. `proprio` omits images. `state` adds privileged geometry. Keep the seed, layout, verdict and `trace.npz` on the evaluator side.
- The default is 20 Hz and 320 × 240 RGB at every tick. `--stride N` reuses the last image set between exposures. Read `exposure_s` for its timestamp. Control rates are 5, 10, 20, 25, 40, 50, 100, 200 and 500 Hz. Integration runs at 2 kHz and joint targets ramp at 500 Hz, all in simulation time.
- Each arm block ends in an absolute gripper opening in metres. Joint angles are in radians. Absolute TCP poses use the fixed base of the corresponding chain and unit xyzw quaternions. Deltas use base or tool axes relative to the preceding target. Malformed and out-of-bounds commands raise ValueError. A valid unreachable pose ends the attempt with unreachable_pose before either arm advances.
- Success gives reward 1 and ends the episode. All other rewards are zero. The budget truncates the episode. `episode.npz` holds actions and observation digests. Add `--record` for `observations.h5`. The `audit` command repeats the physics. Add `--with-images` to regenerate and compare image digests. The player uses the saved generalized positions in `trace.npz`.

## Replay after evaluation

Full `life test` runs include the [offline player and MP4 files](evaluation.md). Use `life demo ... --videos` to capture the reference controller in the same layout. Raw files live in `records/raw/<variant>/<episode>/`. The manual replay below remains available for earlier recordings.

```bash
bash milli life replay runs/lens runs/lens.mp4 --width 640 --samples 12 --fps 10
bash milli life replay runs/lens runs/wrist.png --view wrist --frame 180
```

The default `review` camera uses the completed trace to find one fixed angle with less occlusion. Use `--view` to render a mounted camera instead. Each frame uses an integrated state, with no interpolation through contact. Read the HDF5 for the exact inputs your policy received. MP4 prefers FFmpeg with libx264. The fallback is OpenCV MPEG-4, which some browsers cannot play. `MILLI_REPLAY_DEVICE=OPTIX` and other supported Cycles backends are optional for replay only. `MILLI_REPLAY_DUTY` paces frames without limiting instantaneous GPU occupancy.

## Evidence and limits

The [archived trial log](media/everyday/evidence.json) uses MuJoCo 3.16.0 on Linux x86-64, seed 4. Of 36 reference motions using known poses, 30 completed and six missed a condition. All six separate AC-One negative controls failed the task. There is one example per pair, insufficient to estimate a policy success rate. The physics check ran without rendering, so `images_checked` is `false` there. The gallery contains 90 independently rendered reset images plus 90 views of the saved states during manipulation. The accompanying JSON files report the camera parameters and image hashes. The second set uses the same robot-mounted optics and rendering path as the first. It was generated after the trials.

```bash
bash milli python tools/check_life.py --examples --output runs-check.json
```

Add `--images runs/reset` to check image delivery. No policy was trained. Observations and replays share geometry, materials and body transforms. Contact uses simplified shapes. The lens mount is generic. The buds have no circuit. The divider has articulated sections. Staples move as a bonded strip. The supported zipper has constrained tapes. The filter checks seating only. The model does not predict textile failure, material life or hardware performance. See [asset provenance and licenses](../THIRD_PARTY.md).
