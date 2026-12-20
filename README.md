<p align="center">
  <a href="https://milli-project.github.io/?lang=en">
    <picture>
      <source media="(prefers-color-scheme: dark) and (max-width: 680px)" srcset="docs/media/readme/hero-en-compact-dark.png">
      <source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/hero-en-dark.png">
      <source media="(max-width: 680px)" srcset="docs/media/readme/hero-en-compact.png">
      <img src="docs/media/readme/hero-en.png" width="100%" alt="MILLI · A Benchmark for Fine-Grained Robotic Manipulation">
    </picture>
  </a>
</p>
<p align="center"><strong>63 tasks</strong> across Industrial and Everyday, spanning 13 robots and five manipulation capabilities.</p>
<p align="center"><a href="https://milli-project.github.io/?lang=en">Project</a> &emsp; <a href="https://milli-project.github.io/?lang=en#library">Task library</a> &emsp; <a href="https://milli-project.github.io/?lang=en#matrix">Task matrix</a> &emsp; <a href="https://milli-project.github.io/?lang=en#protocol">Scoring</a> &emsp; <a href="#quick-start">Quick start</a> &emsp; <a href="README.zh-CN.md">简体中文</a></p>

[![Industrial and Everyday simulation replays. Open the task collection.](docs/media/readme/wall.webp)](https://milli-project.github.io/?lang=en#library)

A robot seats a [bearing](https://milli-project.github.io/?lang=en#workcells/10/0/ac/head) with **14 µm of radial clearance**. The same robot fits a [keycap](https://milli-project.github.io/?lang=en#workcells/everyday/keycap/ac) and presses it to check the rebound. MILLI tests both in simulation. The same protocol measures what the robot accomplished and reports safety separately.

## Quick start

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then [download the current source and assets](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip) or clone the repository.

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
```

| [Windows · x64](docs/windows.md) | [Linux · x86-64 and ARM64](docs/platforms.md) | [macOS · Apple Silicon and Intel](docs/platforms.md) |
| :--- | :--- | :--- |
| PowerShell and Visual Studio 2022 C++ x64 Build Tools | GCC and G++. On Ubuntu 24.04 ARM64 the installer can prepare Blender locally. | Apple Command Line Tools. Use a native terminal on Apple Silicon. |
| `.\install.cmd` | `bash install.sh` | `bash install.sh` |
| `.\milli.cmd score catalog --unified` | `bash milli score catalog --unified` | `bash milli score catalog --unified` |

**Open your first report.** Run this short interface test in a fresh output directory. In PowerShell, replace `bash milli` with `.\milli.cmd`.

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

Open **`runs/check/report.html`** locally. The example holds position for four control steps in each of three workcells. Use it to check capture, playback and the report layout. Only full-budget runs qualify for a benchmark score.

## Task collection

One [task matrix](https://milli-project.github.io/?lang=en#matrix) covers **33 Industrial** and **30 Everyday** tasks. A task can test several capabilities. Choose an example to see its replay, physical tolerances and scoring rules.

| Capability | Industrial | Everyday | Tasks |
| :--- | :--- | :--- | ---: |
| [Mounting](https://milli-project.github.io/?lang=en#tasks/mounting) | 23 · [Seat a lens](https://milli-project.github.io/?lang=en#workcells/12/1/ac/head) | 8 · [Mount a camera lens](https://milli-project.github.io/?lang=en#workcells/everyday/lens/ac) | **31** |
| [Insertion](https://milli-project.github.io/?lang=en#tasks/insertion) | 19 · [Connect USB-C](https://milli-project.github.io/?lang=en#workcells/2/0/ac/head) | 24 · [Plug in a laptop](https://milli-project.github.io/?lang=en#workcells/everyday/mac-usb/ac) | **43** |
| [Locking](https://milli-project.github.io/?lang=en#tasks/locking) | 19 · [Lock a ribbon cable](https://milli-project.github.io/?lang=en#workcells/6/0/ac/head) | 9 · [Tighten a bottle cap](https://milli-project.github.io/?lang=en#workcells/everyday/bottle/ac) | **28** |
| [Loosening](https://milli-project.github.io/?lang=en#tasks/loosening) | 4 · [Loosen an M3 screw](https://milli-project.github.io/?lang=en#workcells/4/2/ac/head) | 9 · [Unlock a cabinet](https://milli-project.github.io/?lang=en#workcells/everyday/cabinet/ac) | **13** |
| [Inspection](https://milli-project.github.io/?lang=en#tasks/inspection) | 7 · [Probe a gauge](https://milli-project.github.io/?lang=en#workcells/15/0/ac/head) | 2 · [Test a keycap](https://milli-project.github.io/?lang=en#workcells/everyday/keycap/ac) | **9** |

[AC-One](https://milli-project.github.io/?lang=en#robots/ac) runs all 63 tasks. PiPER, L5 and Panda each run 34. The other nine robots each run all 30 Everyday tasks. That gives **435 supported task–robot combinations**. The [replay collection](https://milli-project.github.io/?lang=en#workcells) shows 225 examples recorded on six robots, including unsuccessful attempts.

## Unified scoring

[Protocol v4](docs/evaluation.md#unified-five-capability-evaluation) (`milli-63-v4`) allows retries within the time budget. For example, after a regrasp, the final [RJ45 assembly](https://milli-project.github.io/?lang=en#workcells/1/0/ac/head) must still make all eight contacts, latch and withstand the external pull. A loose connection can earn partial credit and still fail the task.

| Result | What it measures | `evaluation.json` → `summary.scorecard.groups[]` |
| :--- | :--- | :--- |
| **MILLI score** | How much of each skill the robot demonstrated, on a 0–100 scale | `milli_score` |
| **Functional success** | How often the final result passes all required capability, quality and verification checks | `functional_rate` |
| **Safety compliance** | How often the robot satisfies the safety limits, independently of the functional outcome | `safety_rate` |

$$
S_{\mathrm{MILLI}}=\frac{1}{|\mathcal D|}\sum_{d\in\mathcal D}\frac{1}{|\mathcal T_d|}\sum_{t\in\mathcal T_d} B_{td}
$$

For task $t$ and skill $d$, $B_{td}$ is the mean skill score across episodes. Average the applicable tasks $\mathcal T_d$ for each skill, then give every covered skill in $\mathcal D$ equal weight. The functional success and safety compliance rates give each task equal weight.

A passing check earns 100 points. Measurable shortfalls earn up to 95. An unreached check earns zero. Missing evidence leaves the affected result unavailable. Each scored check contributes to one skill. A stationary or released part needs evidence of progress to earn credit.

[Scoring formulas](https://milli-project.github.io/?lang=en#protocol) &ensp;·&ensp; [Evidence by skill](milli_eval/outcomes.py) &ensp;·&ensp; [milli.points/3](milli_eval/points.py) &ensp;·&ensp; [Scoring tests](tools/test_points.py)

## Evaluate your policy

Start with the [Python environment](examples/environment.py) and [example policy](examples/hold_policy.py). The commands below run a stationary policy on AC-One for one full episode per task. Replace `hold_policy:make` and `examples` with your policy factory and plugin directory.

```bash
bash milli score plan unified runs/plan63 --arm ac --episodes 1 --seed 0 --observation proprio
bash milli score verify runs/plan63
bash milli eval --plan runs/plan63 --out runs/eval63 --agent hold_policy:make --plugins examples --video-renderer mujoco
bash milli verify-export runs/eval63
bash milli score report runs/plan63 runs/eval63 runs/scores63 --require-complete
```

Read **`runs/eval63/report.html`** for the individual checks. The verified report and score table are in **`runs/scores63/report.json`** and **`runs/scores63/scores.csv`**. Compare runs with matching plans, robot, inputs, control settings and budgets. Generate a new plan when the rules change.

- **Two tasks.** Append `--task 2 --task life/lens` to the plan command to evaluate USB-C and a camera lens together. Report the subset and its skill coverage.
- **Vision policies.** Create a fresh plan with `--observation rgb_proprio`. Read `port.active_sides` after reset for the action order. See the [evaluation and video guide](docs/evaluation.md) and [random layouts](docs/random-layouts.md).
- **Batch collection.** [Plan, collect and verify a task/case/episode dataset](docs/collection.md) with unique per-episode seeds, isolated worker processes, resumable staging and strict recording checks.
- **Integrations.** [LeRobot ACT](docs/lerobot.zh-CN.md) · [XPolicyLab](docs/xpolicylab.md) · [Separate policy process](link/)

## Environments and robots

<details>
<summary><strong>Editable MJCF scenes and robot models</strong></summary>

Browse [210 assets](assets/), [45 editable layouts](scenes/) and [13 robot models](assets/robots/). Each robot includes a model, mesh files and camera geometry. The loader checks the corresponding HDF5 reference snapshot.

```bash
bash milli python -m tools.scene --list
bash milli python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1
```

[Scene example](examples/scene.py) · [Scene editing](docs/scenes.zh-CN.md) · [Robot assets](engine/milli_robots/ASSETS.zh-CN.md) · [Industrial tasks](docs/tasks.md) · [Everyday tasks](docs/everyday.md)

</details>

<details>
<summary><strong>Onboard cameras and arm selection</strong></summary>

Single arms provide head and wrist views. Dual arms provide head and both wrists. For AC-One, `--views mounted` keeps all cameras and `--views active` selects the head and active wrist during single-arm control. Use `--hand auto|left|right` to select the arm and `port.control_hand` to read the result.

[![AC-One on the same RJ45 fixture with left- and right-arm control](docs/media/rj45-mounted.webp)](https://milli-project.github.io/?lang=en#workcells/1/0/ac/left_wrist)

[Camera map](runner/data/camera-map.csv) · [Camera assemblies](docs/robot-cameras.pdf) · [AC-One controls](docs/guide.md#ac-one-camera-and-arm-selection) · [Earbud contact forces](docs/airpods-pro.md)

</details>

<details>
<summary><strong>Installation checks, archived cases and releases</strong></summary>

Both installers accept `--physics-only`. Run the full installer again for RGB and video. See [installation](docs/guide.md#installation) and [verification](docs/guide.md#verification). The [v1.3.0 packages](https://github.com/milli-project/MILLI/releases/tag/v1.3.0) contain earlier models. Use this checkout for v4.

The [fixed Industrial registry](runner/data/index.csv) lists 934 runnable cases and 14 exclusions. Its 688 base configurations share [388 initial states](runner/data/MILLI-starts-388.csv). The 246 extensions form a separate schedule. Archived commands such as `bash milli demo runs/first` exercise the local simulator. Inspect `verdict.json` for the local replay and [failure cases](diagnostics/failures/) for examples. Keep these results separate from policy evaluations.

</details>

## Citation and license

[Cite MILLI](https://milli-project.github.io/?lang=en#cite) with your source commit, plan, robot, observation profile and protocol version. The original code and examples use the [MIT license](LICENSE). Retain the [third-party notices](THIRD_PARTY.md) when redistributing models and materials.
