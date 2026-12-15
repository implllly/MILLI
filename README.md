<p align="center">
  <a href="https://milli-project.github.io/"><img src="docs/media/overview.png" alt="MILLI · Mounting, Insertion, Locking, Loosening and Inspection" width="950"></a>
</p>

# MILLI

**Can robots master the last millimeter?** MILLI tests mounting, insertion, locking, loosening and inspection in robotic assembly. A connector can stay in its socket yet fail the test because a finger lost contact during insertion. MILLI records the physical checks behind each verdict.

[中文快速开始](README.zh-CN.md) · [Explore the workcells](https://milli-project.github.io/) · [Download v1.2.0](https://github.com/milli-project/MILLI/releases/tag/v1.2.0) · [Python and evaluation guide](docs/guide.md) · [Task catalog](docs/tasks.md)

## Run your first case

MILLI runs on CPU on Linux (x86-64 and ARM64), macOS (Apple Silicon and Intel) and Windows x64. The first installation downloads Python dependencies. It requires no GPU, display, ROS, physical robot, private service or model weights.

### Windows x64

Download the [**Windows ZIP with models and prebuilt DLLs**](https://github.com/milli-project/MILLI/releases/download/v1.2.0/MILLI-v1.2.0-windows-x64.zip). Extract it to a writable folder. With [uv](https://docs.astral.sh/uv/) installed, open PowerShell beside `install.cmd`.

```powershell
.\install.cmd
.\milli.cmd demo runs\first
.\milli.cmd render runs\cameras
```

The Windows ZIP runs without WSL or a compiler. Building a Git checkout uses the same commands with Visual Studio 2022 C++ x64 tools installed. See [Windows setup and troubleshooting](docs/windows.md), including the physics-only option and the inspection of native replays. For other commands on this page replace `bash milli` with `.\milli.cmd`.

### Linux and macOS

Use [uv](https://docs.astral.sh/uv/) and a native terminal. The [**source ZIP with robot models and workcells**](https://github.com/milli-project/MILLI/releases/download/v1.2.0/MILLI-v1.2.0-source.zip) works on both systems. If you extracted it, open the project folder and start at `bash install.sh`.

- **Linux x86-64 or ARM64**. Install GCC and G++. For ARM cameras the installer can prepare a local Blender runtime on Ubuntu 24.04.
- **Apple Silicon or Intel Mac**. Install the Apple Command Line Tools with `xcode-select --install` if needed. Use a native arm64 shell on Apple Silicon.

See [Linux and macOS setup](docs/platforms.md) for prerequisites, replay modes and camera differences.

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
bash install.sh
bash milli demo runs/first
```

### Check the result

The installation test holds an RJ45 plug still for two actions. Expect `strict: false` followed by `Physics and capture OK`. The demo replays 1,963 AC-One commands to lift a bridge plate and hold it clear of the fixture. Look for `strict: true` and 11 checks in `runs/first/verdict.json`. These are fixed commands. Only user submissions count toward policy scores.

Use `--physics-only` on either installer for a smaller setup. Run the full installer later to add RGB. Choose a new output folder for each run. [Package list and replay guide](docs/guide.md#installation).

## See what the policy sees

```bash
bash milli tasks
bash milli station 2
bash milli render runs/usb-c --key base/02-ac-n00
bash milli record-info runs/usb-c
```

| AC-One head | AC-One left wrist |
|:--:|:--:|
| ![USB-C workcell](docs/media/usb-c-head.png) | ![USB-C plug at the feeder](docs/media/usb-c-left_wrist.png) |

These are actual 320 × 240 frames from the capture stream. `render` exports the mounted views to `runs/usb-c/frames/`. Different robots have different mounts. [Camera map](runner/data/camera-map.csv).

## Reproduce, inspect, then evaluate

```bash
bash milli demo runs/both-pins --number 33
bash milli demo runs/rj45 --number 1
bash milli criteria 1
bash milli python examples/environment.py
bash milli run base/31-ac-n00 runs/probe --agent hold_policy:make --plugins examples --frames 3 --record
bash milli audit runs/probe
bash milli score catalog
```

* **15 workcells and 33 tasks.** The benchmarks include a threaded M3 cycle, a six-pin board header, a retaining ring, an optical lens and a two-pin gauge. [Mechanical checks](runner/data/metrics.csv) describe the limits.
* **Four robots and 45 task–robot pairs.** AC-One covers all 33 tasks. PiPER, L5 and Panda extend RJ45, USB-C, USB-A and ICSP. The registry contains 934 executable cases and 14 explicitly excluded layouts. It includes shared starting conditions. A case count is not a count of independent trials.
* **Reference evidence.** The 33 AC-One archives include 32 strict passes and one RJ45 rejection. They contain fixed commands from reference layouts. The [failure pack](diagnostics/failures) contains 33 labels and 32 distinct command arrays, including truncated sequences. Neither collection estimates policy performance.
* **Policy interface.** Gymnasium-style stepping, action chunks, named skill dispatch, a separate Python model process, lossless HDF5 recording and offline scorecards are included. A short probe has a separate budget label and cannot claim a full evaluation score.

See the [guide](docs/guide.md) for the complete workflow, [the test commands](docs/guide.md#verification) for release checks, and the [optional Windows progress widget](desktop/widget) for development status. Report the commit, case keys, robot, observation and command modes, control rate, split, exclusions and full-budget coverage with results. Simulated checks do not establish real-world tolerances or safety.

## License

MILLI's original code and examples are [MIT licensed](LICENSE). Retain the [upstream model and material notices](THIRD_PARTY.md) when redistributing the assets.
