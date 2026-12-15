<p align="center">
  <a href="https://milli-project.github.io/"><img src="docs/media/overview.png" alt="MILLI · Mounting, Insertion, Locking, Loosening and Inspection" width="950"></a>
</p>

# MILLI

**Can robots master the last millimeter?** MILLI tests mounting, insertion, locking, loosening and inspection in robotic assembly. A connector can stay in its socket yet fail the test because a finger lost contact during insertion. MILLI records the physical checks behind each verdict.

[中文快速开始](README.zh-CN.md) · [Explore the workcells](https://milli-project.github.io/) · [Download source and assets](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip) · [Python and evaluation guide](docs/guide.md) · [Task catalog](docs/tasks.md)

## Run your first case

Use x86-64 Linux with GCC, G++, Bash and [uv](https://docs.astral.sh/uv/). We tested on Ubuntu 24.04. The simulator runs on CPU without a display, ROS, a GPU, a robot, private services or model weights. The first install downloads pinned Python packages. GitHub's ZIP works too. Extract it, enter the extracted directory and start at the installation command.

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
bash install.sh
bash milli demo runs/first
```

The installer builds the native observers and tests an RJ45 hold command. **The smoke test expects `strict: false`** because nothing was assembled. The demo then replays 1,963 AC-One commands to lift a bridge plate and hold it clear of the fixture. Look for `strict: true` and eleven checks in `runs/first/verdict.json`.

For a smaller install use `bash install.sh --physics-only`. Running the full installation later adds onboard RGB. See [system packages and troubleshooting](docs/guide.md#installation) for an Ubuntu setup, Python without uv and troubleshooting. Choose a fresh output directory for each run.

## See what the policy sees

```bash
bash milli tasks
bash milli station 2
bash milli render runs/cameras --key base/02-ac-n00
bash milli record-info runs/cameras
```

| AC-One head | AC-One left wrist |
|:--:|:--:|
| ![USB-C workcell](docs/media/usb-c-head.png) | ![USB-C plug at the feeder](docs/media/usb-c-left_wrist.png) |

These are actual 320 × 240 frames from the capture stream. `render` exports the mounted views to `runs/cameras/frames/`. Different robots have different mounts. [Camera map](runner/data/camera-map.csv).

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
