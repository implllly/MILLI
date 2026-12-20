<p align="center">
  <a href="https://milli-project.github.io/?lang=en#workcells/10/0/ac/head">
    <picture>
      <source media="(max-width: 680px), (min-width: 768px) and (max-width: 959px)" srcset="docs/media/readme/milli-en-compact.webp">
      <img src="docs/media/readme/milli-en.webp" width="100%" alt="MILLI — Can robots master the last millimeter? Robotic assembly benchmark with 15 workcells, 33 tasks, 4 robots and 934 runnable cases. Exploded view of the bearing, circlip and shaft.">
    </picture>
  </a>
</p>

<p align="center">
  <a href="README.zh-CN.md" lang="zh-CN" title="简体中文">中文</a>&ensp;
  <strong><a href="https://milli-project.github.io/?lang=en#workcells" title="Explore all 15 workcells">Tasks</a></strong>&ensp;
  <a href="https://milli-project.github.io/?lang=en#environments" title="Watch simulation videos">Demos</a>&ensp;
  <a href="https://github.com/milli-project/MILLI/releases/tag/v1.3.0" title="Download MILLI v1.3.0">Download</a>&nbsp;&nbsp;&nbsp;<a href="docs/guide.md" title="Developer guide">Docs</a>
</p>

**MILLI** tests mounting, insertion, locking, loosening and inspection in simulation. In the [bearing workcell](https://milli-project.github.io/?lang=en#workcells/10/0/ac/head), a 20&nbsp;mm bore fits over a 19.972&nbsp;mm shaft with just **14&nbsp;µm of radial clearance**. The robot must seat the bearing, fit the circlip and pass a pull test.

<p align="center">
  <a href="https://milli-project.github.io/?lang=en#matrix">
    <picture>
      <source media="(max-width: 680px), (min-width: 768px) and (max-width: 959px)" srcset="docs/media/readme/skills-en-compact.webp">
      <img src="docs/media/readme/skills-en.webp" width="100%" alt="Open the capability matrix. AC-One camera views of an optical lens, a USB-C plug, a ribbon cable latch, an M3 screw and a two-pin gauge.">
    </picture>
  </a>
</p>

[All 33 industrial tasks](docs/tasks.md) run on AC-One. PiPER, L5 and Panda also support RJ45, USB-C, USB-A and ICSP, for a total of [45 task–robot pairs](runner/data/MILLI-v1.0-robots.csv). MuJoCo simulates contact. Blender renders the onboard views.

This checkout includes [13 standalone MJCF robot models](assets/robots/) with camera housings and collision geometry. MILLI loads `assets/robots/<id>/model.xml` with the adjacent `asset.json` and `meshes/` directory. It checks the corresponding HDF5 reference snapshot at load time. [Original six camera assemblies (PDF)](docs/robot-cameras.pdf) · [Robot assets and snapshots (Chinese)](engine/milli_robots/ASSETS.zh-CN.md)

## Editable MJCF scenes

Run `python -m tools.scene --list` to browse the [210 assets](assets/). Each of the [45 editable layouts](scenes/) includes a calibrated reference rig. Use `--unmounted` to load fixtures alone, or run `python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1` to exercise the native controller and scoring. See the [Python example](examples/scene.py) and [scene guide (Chinese)](docs/scenes.zh-CN.md).

## Unified MILLI evaluation

[One plan and scorecard](docs/evaluation.md#unified-five-capability-evaluation) cover 33 industrial and 30 Everyday tasks. Run `bash milli score catalog --unified` for supported robots and checks. Use `bash milli score plan unified runs/plan63 --arm ac` to generate a reproducible suite. MILLI Evaluation Protocol v2 derives strict success from the applicable physical checks. It reports five task-balanced capability rates and a score out of 100 when all five are covered with complete evidence and full budgets.

## Everyday

[24 optional household tasks](docs/everyday-extension.md) cover power connectors, refill changes, keyed locks, plant care and more. Run `milli life expansion` to list IDs, instructions and robots.

[**Watch the six tasks**](https://milli-project.github.io/everyday/?lang=en#replay/lens/piper/head) · [Onboard cameras](https://milli-project.github.io/everyday/?lang=en#cameras/lens/dual_piper/left_wrist/operation) · [Trial log](https://milli-project.github.io/everyday/?lang=en#records/zipper/panda/head) · [Run Everyday](docs/everyday.md)

[![MILLI Everyday. Mount a lens, return earbuds, thread a six-hole divider, reload a stapler, zip a denim jacket and fit a lint filter. Fixed replay cameras.](docs/media/everyday/workcells.webp)](https://milli-project.github.io/everyday/?lang=en#replay/lens/piper/head)

The current checkout supports [13 robots across all 30 Everyday tasks](docs/everyday.md#robots-and-cameras). The original gallery covers **six tasks on six robots**, including Dual PiPER and Tianji Marvin Pro. Single arms receive head and wrist images. Dual arms receive the head and both wrists. The video camera is available only after evaluation. The [examples](docs/media/everyday/evidence.json) use known poses and stay outside the industrial scorecard.

**Docking AirPods Pro** · [Match contact loads to the video](https://milli-project.github.io/everyday/?lang=en#replay/earbuds/tianji/head) · [Calibration guide](docs/airpods-pro.md)

Inspect attraction, spring contact and hinge torque. The 2 kHz log is reproducible. Default parameters await physical measurements.

[Source and assets](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) · [Windows x64](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) · [Offline viewer](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-everyday.zip)

## Quick start · Industrial tasks

For the standalone MJCF assets, install from this checkout. The v1.3.0 ZIPs below use the original assets. Install [uv](https://docs.astral.sh/uv/) and run the commands from a writable project folder. The first install needs internet access. Simulation and rendering run on CPU without a display, GPU, ROS, robot or model weights.

### Linux and macOS

[**Download source and assets**](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) · [Platform guide](docs/platforms.md)

Linux x86-64 and ARM64 require GCC and G++. Apple Silicon and Intel Macs require Apple Command Line Tools.

```bash
bash install.sh
bash milli demo runs/first
```

### Windows x64

[**Download Windows ZIP**](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) · [Windows guide](docs/windows.md)

Use PowerShell. The package includes 28 prebuilt DLLs and runs without WSL or a compiler.

```powershell
.\install.cmd
.\milli.cmd demo runs\first
```

<details>
<summary><strong>Source install, physics-only mode and verification</strong></summary>

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
```

Run the installer above for your platform. Building a Windows checkout requires Visual Studio 2022 C++ x64 tools. On Ubuntu 24.04 ARM64 the installer can prepare a local Blender runtime. On macOS use `xcode-select --install` if needed. Use a native terminal on Apple Silicon.

Both installers accept `--physics-only`. Rerun the full installer to enable RGB. The full install tests capture by holding an RJ45 plug still for two steps. Expect `strict: false` followed by `Physics and capture OK`.

[Package requirements](docs/guide.md#installation) · [Verification commands](docs/guide.md#verification) · [SHA-256 checksums](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt)

</details>

## Read a verdict

Open `runs/first/verdict.json` and look for `strict` and `failed`. The first demo lifts a bridge plate. Next, replay the RJ45 insertion. Compare the current verdict with the archived checks printed by `criteria`.

```bash
bash milli demo runs/rj45 --number 1
bash milli criteria 1
```

Use a fresh output folder for each run. In PowerShell, replace `bash milli` with `.\milli.cmd`.

| Archived AC-One replay | Original verdict |
| :--- | :--- |
| [Bridge lift](https://milli-project.github.io/?lang=en#workcells/15/1/ac/head)<br>**Pass**&nbsp;11/11 | After 1,963 commands, the robot holds the plate steady above the feeder. |
| [RJ45 insertion](https://milli-project.github.io/?lang=en#workcells/1/0/ac/head)<br>**Fail**&nbsp;6/7 | The plug stays seated and earns a terminal reward of 1. One finger loses contact during insertion, failing the `control` check. |

The original [check list](runner/data/metrics.csv) records the archived verdict. Current runs use [bounded contact losses and dwell times](docs/evaluation.md#contact-repeat-visits-and-dwell-times). The archived RJ45 trace has nine isolated dips totaling 0.225 ms and meets the current grip rule. A new replay uses the installed model. Reference commands do not measure policy success.

<details>
<summary><strong>Reference runs, failure cases and shared starts</strong></summary>

- The 33 archived AC-One replays include 32 strict passes and the RJ45 failure. The [failure pack](diagnostics/failures) contains 33 task labels and 32 distinct command arrays, including truncated sequences.
- The [registry](runner/data/index.csv) contains 934 runnable cases and 14 exclusions. The 688 base cases share [388 physical starts](runner/data/MILLI-starts-388.csv). The extension includes 49 layouts shared by all four robots. Case counts alone do not establish independent trials.
- The demo applies archived commands to the current model and audits the resulting local trace. Historical results are for reference. Examples 2 and 3 used the retired 800 Hz clock. Inspect those recordings with `milli example 2 --json`.

```bash
bash milli demo runs/both-pins --number 33
bash milli example 1 --json
bash milli python diagnostics/failures/failures.py compare 2 runner
```

</details>

## Onboard cameras

[![One fixed RJ45 fixture. Head, left wrist and right wrist images for left- and right-arm control.](docs/media/rj45-mounted.webp)](https://milli-project.github.io/?lang=en#workcells/1/0/ac/left_wrist)

**AC-One · RJ45**　The case fixes the parts and seed. RGB observations include `head`, `left_wrist` and `right_wrist` together. Choose the actuator chain independently with `--hand auto|left|right`. A policy reads the resolved chain from `port.control_hand`.

```bash
bash milli cameras base/01-ac-n08
bash milli render runs/rj45 --key base/01-ac-n08 --hand left
bash milli record-info runs/rj45
```

Inspect the synchronized exposures in `runs/rj45/frames/`. [Case-by-case sensor and arm map](runner/data/camera-map.csv) · [Left-arm integration](docs/guide.md#ac-one-camera-and-arm-selection) · [USB-C views](https://milli-project.github.io/?lang=en#workcells/2/0/ac/left_wrist/base)

## Evaluate your policy

Industrial and Everyday use one robot model and control interface per embodiment. The [Python example](examples/environment.py) runs the same policy on both. Read `port.active_sides` after reset to obtain the action order. Regenerate plans and action data for `milli.robot/1`.

[LeRobot ACT with AC-One RJ45](docs/lerobot.zh-CN.md) covers training, loading a checkpoint in MILLI, and running the same task from LeRobot's evaluator.

**[Evaluation and video](docs/evaluation.md)** · Run `bash milli eval --plan examples/eval.json --out runs/check` from the current checkout. Open `runs/check/report.html` to review the original simulation from a fixed camera alongside the RGB views delivered to the policy. Browse `videos/global/` and `videos/inputs/` directly or load `episodes.csv` for analysis.

**Three levels of scoring** · Open `runs/check/report.html` for the MILLI score, five capabilities and strict success rate. Choose a task for its mean score and select an episode bar for measurements, points and synchronized replay. All 63 tasks also export the scores to [`evaluation.json`](docs/evaluation.md#reading-evaluationjson) and `episodes.csv`.

**Fresh layouts on `main`** · [Download current source](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip) · [Layout and control guide](docs/random-layouts.md)

After installing this checkout, try `bash milli test 1 runs/new --agent hold --frames 2 --record` (Windows `.\milli.cmd test 1 runs\new --agent hold --frames 2 --record`). Omit the seed to draw a new layout or add `--seed 42` to repeat one. The policy starts at the robot’s home posture for 31 tasks. `--posture ready` selects a pre-grasp comparison. Tasks 06 and 07 preserve their M3 handoffs. Fixed `run` keys use their registered starts. Archived demos retain their recorded action chains.

Start with the [Python environment](examples/environment.py) or the [example agent](examples/hold_policy.py). The interface supports Gymnasium-style stepping, action chunks, skill dispatch and a [separate model process](link). Choose onboard RGB, proprioception, both, or a separately reported privileged state.

[Run MILLI with XPolicyLab](docs/xpolicylab.md). Register the benchmark with `bash milli xpl setup`, then use `MILLI` as the first argument to the policy’s own `eval.sh`. Run `bash milli xpl tasks` to see compatible tasks and robots.

```bash
bash milli python examples/environment.py
bash milli score catalog
```

<details>
<summary><strong>Test the interface with a three-frame recording</strong></summary>

Choose the command for your shell. The example agent repeats its joint targets for three frames. The scorecard excludes this short test.

```bash
bash milli run base/31-ac-n00 \
  runs/probe --agent hold_policy:make \
  --plugins examples --frames 3 --record
bash milli audit runs/probe
```

```powershell
.\milli.cmd run base/31-ac-n00 `
  runs\probe --agent hold_policy:make `
  --plugins examples --frames 3 --record
.\milli.cmd audit runs\probe
```

</details>

For [full evaluation](docs/guide.md#recording-and-scoring), record the commit, cases, robot, observations, command mode, rate, split, exclusions and coverage. Simulation results do not establish real-world tolerances or safety.

## Citation and license

[Project BibTeX](https://milli-project.github.io/?lang=en#cite) · [Metric guide](https://milli-project.github.io/data/MILLI-report.pdf) · [Optional Windows progress widget](desktop/widget)

MILLI v1.3.0 retains the task keys and physical verdicts. Report versions, sensor profiles and arm settings separately. The original code and examples use the [MIT license](LICENSE). Keep the [third-party notices](THIRD_PARTY.md) when redistributing models and materials.
