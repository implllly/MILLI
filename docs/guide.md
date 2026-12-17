# Running MILLI

[Home](../README.md) · [中文](../README.zh-CN.md) · [Task catalog](tasks.md) · [Third-party notices](../THIRD_PARTY.md)

Use the current checkout for [unified evaluation](evaluation.md#unified-five-capability-evaluation) across all 63 tasks. The original [MILLI Everyday](everyday.md) commands remain available. Run `bash milli life list` or `.\milli.cmd life list` to see its tasks and mounted cameras. The industrial registry below uses its own cases and scoring.

## Installation

See [Linux and macOS prerequisites](platforms.md) for x86-64 Linux, ARM64 Linux, Apple Silicon and Intel Macs. [Windows x64 instructions](windows.md) cover PowerShell and the prebuilt package. The examples below use Bash. Use a writable local filesystem.

Python 3.10 runs MuJoCo 3.16, the controller interface and HDF5. Linux x86-64, Windows x64 and macOS use a separate Python 3.11 process with Blender 4.5.3 for CPU RGB. Linux ARM64 uses a native Blender process. Install [uv](https://docs.astral.sh/uv/getting-started/installation/) or supply the required Python versions with venv and pip. Allow several GB for the environments, package cache and output.

A minimal Ubuntu 24.04 x86-64 installation may need these packages. Install only the ones you lack.

```bash
sudo apt-get update
sudo apt-get install -y git build-essential ca-certificates libgl1 libegl1 libglib2.0-0t64 libsm6 libxrender1 libxfixes3 libxi6 libxkbcommon0 libxext6 libxxf86vm1 libgomp1 libxrandr2 libxinerama1 libxcursor1
bash install.sh
bash milli --help
```

* The first download uses the configured Python package index. To select a local mirror, set `UV_DEFAULT_INDEX` for uv or `PIP_INDEX_URL` for pip. After successful setup, the supplied cases need no network. There are no submodules or Git LFS pointers.
* If you only need physical control and scoring, use `bash install.sh --physics-only`. The default camera commands require the full install. Use `proprio` for the small installation.
* Keep assertions enabled. Use the repo launchers to avoid resolving a different MuJoCo or Blender. If moving the project, extract a fresh copy and reinstall at the new location so virtual environments and linked libraries have valid paths.
* Keep original filename spelling, case and line endings. The source tree is compatible with the default Windows filesystem. Use a new output path for every run.
* A floating-point or compiler change can break exact replay. Retain the captured report, platform and exact package versions when reporting a mismatch.

### Reference replay

`demo --mode archive` requires an exact match with the supplied Linux recording. In `--mode native`, verify the reference NPZ, execute commands in a fresh native environment and audit the resulting trace against a second local run. Check `compared_to_archive` for platform differences. Only the native report determines the verdict in that mode. The default is archive on Linux x86-64 and native on Linux ARM64, macOS and Windows. User-submitted trajectories always use the original strict audit.

## Cases, starts and cameras

For fresh test-time placements and a home versus pre-grasp comparison, see [Random layouts](random-layouts.md). The registered cases below use the original fixed keys.

```bash
bash milli tasks --capability inspection
bash milli cases --number 2 --arm piper
bash milli cases --excluded
bash milli starts --station 4
bash milli cameras base/02-ac-n00
bash milli example 1 --failure
```

The [registry](../runner/data/index.csv) includes exclusions. The basic track has 688 cases grouped into [388 starts](../runner/data/MILLI-starts-388.csv). Several objectives can start from the same physical setup. The expansion adds 196 cases on 49 common four-robot layouts, 30 robot-specific ICSP cases, 12 tolerance changes and 8 faults. There are 14 further rows with a visibility or IK exclusion. Do not include exclusions in the denominator. The seeds are public.

Use the full key. A task ID alone does not specify robot, start, workcell track, variant or seed. A feed run begins at the supply fixture. A handoff starts from a specified intermediate state. A recorded reset prefix only establishes that start. The policy owns subsequent commands in registered evaluations. Keep feed and handoff results separate. M3 uses distinct insertion, drive, undo, return and full-cycle objectives. Case 5 uses corrected instruction order by default. `--original` selects its historical instruction.

## AC-One camera and arm selection

A registered key selects a fixture and seed. From v1.3.0 every runnable AC-One RGB case exposes three synchronized, named images. Changing the controlled side can change the starting joint configuration, grip orientation and pixels. It keeps the physical placement and the case ID.

```bash
bash milli cameras base/01-ac-n08
bash milli run base/01-ac-n08 runs/left --hand left --agent ac_one:make --plugins examples --observation rgb_proprio --frames 2 --record
bash milli audit runs/left
bash milli python link/inspect_record.py runs/left/observations.h5
```

On Windows replace `bash milli` with `.\milli.cmd`. The [example](../examples/ac_one.py) only holds targets. It selects `obs["images"]["head"]` and `obs["images"]["left_wrist"]` for a two-view input while retaining all three views in the recording. A three-view model also reads `right_wrist`. Keep the camera order, calibration, rate, units, normalization and joint order from training. Never mirror an image or relabel the other arm.

```python
from milli_sim import environment

with environment("base/01-ac-n08", hand="left", observation="rgb_proprio") as (case, env):
    port = env.interface()
    assert port.control_hand == "left" and port.calibration.joints[0] == "left_j1"
    obs, _ = env.reset()
    head, wrist = (obs["images"][name] for name in ("head", "left_wrist"))
```

- Look up `control_hand` (the default) and `available_hands` for each key in the [camera map](../runner/data/camera-map.csv). `--hand auto` selects a feasible approach before the policy starts. Explicit `left` or `right` must succeed on that exact fixture. Incompatible requests stop before evaluation. `both` is one bimanual interface and `single` denotes a single-arm robot.
- All 20 base cases per connector (RJ45, USB-C and USB-A) support either hand. In the base **test** split the counts are 12, 8 and 12. The two USB-C extensions `usb_c/common/04/ac` and `usb_c/common/05/ac` require right-arm control. M3 retains its physical right-arm chain. Every one of these AC-One visual cases has all three cameras.
- A single AC-One action block has six joint targets and one opening for `joint`. Dual control has two such blocks, left then right. Read the port limits for other modes. An idle wrist still sees the scene. The camera count never determines the number or order of action blocks.
- `milli run` defaults to proprioception. Request `rgb` or `rgb_proprio` explicitly. Check `interface.json` and `launch.json` for the actual chain and camera order. Recreate separate-process adapter signatures from new recordings. The signature now includes `control_hand` even for RGB-only input.
- Use the same requested hand in the score plan and the submitted runs. An incompatible plan fails without dropping rows. For example, `bash milli score plan test runs/rj-left.json --task 1 --arm ac --hand left --observation rgb_proprio`. The registered **test split** differs from the `milli test` command for new random layouts.
- Keep historical recordings, fixed-action demonstrations and v1.3.0 evaluations separate. The legacy auditor recognizes the previous fixed runner by its fingerprint and restores the recorded action and view contract. A historical right-wrist frame does not specify a new policy's sensor set.

## Integrating a policy

```python
from milli_sim import environment

with environment("base/31-ac-n00", observation="proprio", command="joint",
                 language="en", horizon=3) as (case, env):
    from precisionbench.catalog import hold
    observation, info = env.reset(seed=case.seed)
    while True:
        action = hold(observation)  # replace with your policy
        observation, reward, terminated, truncated, info = env.step(action)
        if terminated or truncated:
            print(env.report())
            break
```

See [the runnable version](../examples/environment.py). Use `bash milli python my_script.py`. The session sets a working directory for relative model paths and restores it at exit. Resolve your own output paths first. Use separate worker processes for independent simulations and instruction revisions.

To enumerate valid rows in code, open `with milli_sim.session() as wc` and iterate over `wc.schedule(arm="panda").values()`. Use `wc.index()` to see every row including exclusions.

| Option | Contract |
|---|---|
| `--hand` | `auto` by default. AC-One accepts `left` or `right` when the case supports that action chain. |
| `--observation` | `rgb` or `rgb_proprio` uses the registered cameras. `proprio` omits images. Label `state` runs as privileged. |
| `--action` | `joint`, `pose_base`, `delta_base` or `delta_tool`. Inspect the actual port dimensions and limits per robot. |
| `--hz`, `--stride` | Control frequency and control ticks between camera exposures. The last image may be reused between exposures. |
| `--chunk` | Upper bound on commands from one policy call. Use finite arrays of shape `(D,)` or `(K,D)`. |
| `--plugins`, `--agent` | A local trusted module directory and a `module:factory` entry point. Functions receive a read-only observation snapshot. |
| `--record` | Adds HDF5 to raw diagnostics. Full evaluations automatically include a recording with observation timestamps, action stream, distinct images, camera indices and audit data. |

[hold_policy.py](../examples/hold_policy.py) demonstrates a direct callable and named dispatch with `Invoke`. These hold the previous targets to exercise the interface. Real policies supply every action. The runner validates dimensions, bounds, timing and chunk sizes. Do not run untrusted code. The in-process API and local model worker are not security sandboxes.

```bash
bash milli run base/31-ac-n00 runs/agent --agent hold_policy:routed --plugins examples --frames 3 --record
bash milli audit runs/agent
bash milli record-info runs/agent
bash milli python link/check_link.py runner --workcell engine
```

The [worker example](../link/example.py) is a local process with a pinned interface signature. Use an absolute path to your configuration, which names an adapter script and optionally a different Python executable. The example holds its input position and includes no learned weights. The default worker runs on CPU. With the included configuration use the exact sensor pair, control mode and frequency below.

```bash
MILLI_POLICY_CONFIG="$PWD/link/example.json" bash milli run usb_c/common/00/piper runs/link --agent milli_link:make --observation rgb_proprio --hz 50 --frames 2 --stride 2 --record
bash milli frames runs/link
```

For AC-One USB workcells controlled by the left arm, you can additionally inspect an alternative jaw finish. Use `bash milli material run base/02-ac-n00 runs/finish --hand left --agent hold --frames 1 --observation rgb_proprio --record` followed by `bash milli frames runs/finish`. Its separate version marker keeps it out of standard scores.

## Recording and scoring

Full evaluations include [video and an offline player](evaluation.md). Use `bash milli eval --plan examples/eval.json --out runs/check` to try all three tracks. The raw files described below live under `records/raw/<variant>/<episode>/`. The partial submission example explicitly keeps the previous flat layout.

Each run produces `interface.json`, a launch description, `episode.npz`, a native report and a result JSON file. The HDF5 recording is stored as `observations.h5`. Use `bash milli record-info DIR` for an integrity check or `bash milli frames DIR` to export exposed camera frames. The [reader](../runner/capture.py) maps observation indices to the corresponding image sets. The original [two-step PiPER capture](../runner/sample/demo) is a file-format example. Its historical launch fingerprint predates this public packaging.

Use an explicit plan before evaluating a method. A minimal partial submission for task 31 follows. The included hold policy intentionally never lifts the part. Use this example to check the mechanics of scoring, then change the method, label and output paths.

```bash
bash milli score plan dev runs/plan --task 31 --arm ac --observation proprio
bash milli run base/31-ac-n00 runs/entries/first --agent hold_policy:make --plugins examples --label hold-v1 --raw-only --record
bash milli audit runs/entries/first >runs/entries/first/audit.json
bash milli score report runs/plan runs/entries runs/scores --require-receipts
```

Use one subdirectory per episode. Keep receipts in the corresponding run directory. `--require-complete` enforces full coverage. Record the predeclared suite, observations, frequency, language, checkpoint, missing entries, variants and number of eligible cases. Avoid pooling stress conditions with nominal cases or interpreting repeated objectives as independent layouts.

The scorecard checks the files and coverage. The native audit re-simulates the trajectory and checks the exact build. A receipt alone is not a cryptographic proof of execution. A positive terminal reward can coexist with `strict=false`. Use the strict verdict and inspect individual required checks. A run with `--frames` is diagnostic and the scorecard rejects it.

## Verification

Run `bash milli python tools/check_views.py --rgb` to verify both camera and actuator routing on the installed simulator. Add `--all` for a movement check on both sides of every base connector.

```bash
bash milli verify --engine
bash milli smoke
bash milli check-tasks
bash milli python tools/check_grippers.py
bash milli python scorecard/test_score.py
bash milli python diagnostics/failures/failures.py verify
bash milli python diagnostics/rj45/read_feed.py
bash milli demo runs/two-pins --number 33
```

The first command checks the runner manifest and matches all registry rows with the engine. The bounded task check opens all 33 base objectives plus four cross-track cases. It requests one stationary step per case and checks that the native verdict is Boolean. This checks integration, without estimating success rates.

For a slower replay use `bash milli demo runs/power --number 2`. Its 4,088 commands replay at an 800 Hz control clock with many smaller physics steps. A simulation second may take substantially longer than a wall-clock second. The M3 full cycle has 209,820 commands. Prefer the short demo for setup. Use `bash milli example 2 --json` to inspect the archived result without running physics.
