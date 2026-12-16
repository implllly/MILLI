# MILLI on Linux and macOS

[中文说明](platforms.zh-CN.md) · [Windows x64](windows.md) · [Evaluation guide](guide.md)

Start with the [source and assets ZIP](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) or a Git checkout. The same files support Linux and macOS. Unpack into a new writable directory on the machine that will run the simulator. Keep several GB free for the runtimes and your recordings. Compare the download with the [published checksums](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt) using `sha256sum` on Linux or `shasum -a 256` on macOS.

## 1. Choose the native environment

Install [uv](https://docs.astral.sh/uv/getting-started/installation/) and run `uname -sm` in your terminal.

| Host | Prerequisites | RGB worker |
|---|---|---|
| Linux x86_64 | GCC and G++, [Ubuntu libraries](guide.md#installation) | Blender 4.5.3 |
| Linux aarch64 | GCC and G++, Ubuntu 24.04 with the universe package index or an existing Blender installation | Native Blender 4.x. Tested with 4.0.2 on Spark and Thor |
| Darwin arm64 | Apple Command Line Tools, native Apple Silicon terminal | Blender 4.5.3 |
| Darwin x86_64 | Intel CPU and Apple Command Line Tools | Blender 4.5.3 |

On a Mac, run `xcode-select --install` if `xcrun --find clang` fails. On Apple Silicon, close any terminal running under Rosetta and open a native shell. The installer checks both the process architecture and the Python interpreter. The Mac tests use macOS 15. No virtual machine, display, GPU, ROS installation or robot is needed.

## 2. Install and run

Open the directory containing `install.sh`.

```bash
bash install.sh
bash milli demo runs/first
bash milli render runs/usb --key base/02-ac-n00
bash milli record-info runs/usb
```

The first install downloads dependencies. It builds 28 CPU libraries, checks the MuJoCo 3.16.0 ABI, and records two stationary RJ45 steps. The expected installation result includes `strict: false` and `Physics and capture OK`. For physics and scoring only, use `bash install.sh --physics-only`. Run the full installer later to enable camera observations. Each demo or recording needs an unused output directory.

- `runs/first/verdict.json` shows the local outcome for 1,963 fixed commands. The bridge lift should pass all 11 checks. Run `bash milli demo runs/cable --number 1` to inspect a contrasting RJ45 example. The plug stays in the port and the terminal reward is 1, but the grasp loses controlled contact. Inspect `strict` and `failed`.
- `runs/usb/observations.h5` stores two synchronized exposures for each mounted camera, before and after a hold. Open `runs/usb/frames/` to see the head, left wrist and right wrist images. A hold is a capture test.
- `bash milli check-tasks` checks resets, one step and verdicts for the 33 base objectives and four additional cases. `bash milli python tools/check_grippers.py` compares three USB-C model signatures against the Linux x86-64 reference and rejects altered contact geometry. Neither command measures policy success.

## Platform details

**Linux ARM64.** On Ubuntu 24.04 the installer looks for `blender` on PATH. If absent, it resolves the missing packages through system `python3-apt`, verifies their SHA-256 hashes against trusted Ubuntu package metadata and extracts them under `engine/optics/arm`. It needs `/usr/bin/python3`, `dpkg-deb` and up-to-date Ubuntu indexes. It does not run a system package transaction. To select an Ubuntu Ports mirror, set `MILLI_UBUNTU_MIRROR` to its HTTPS base URL ending in `/ubuntu-ports`. For a private toolchain, pass executable paths such as `CXX=/path/to/g++ bash install.sh`.

With your own Blender use `MILLI_BLENDER=/path/to/blender bash install.sh`. It needs Cycles and Python 3.11 or 3.12. RGB uses a separate CPU denoising process with linear color, albedo and normal passes. For a local copy of [Open Image Denoise 2.4.1](https://conda.anaconda.org/conda-forge/linux-aarch64/openimagedenoise-2.4.1-h2543447_1.conda), set `MILLI_OIDN_ARCHIVE` to the file path. The installer verifies the same digest as the online package. Camera poses, labels and exposure ticks are shared across hosts. Blender versions can produce different pixel values.

**Intel Mac.** The installer downloads the MILLI build of the MuJoCo 3.16.0 Python bindings and checks its SHA-256 before installation. Set `MILLI_INTEL_WHEEL` to use a local copy of [the same wheel](https://github.com/milli-project/MILLI/releases/download/v1.2.0/mujoco-3.16.0-cp310-cp310-macosx_11_0_x86_64.whl). An integrity failure stops the install.

If the binary download is unavailable or you run `MILLI_MUJOCO_SOURCE=1 bash install.sh`, the installer verifies the [MuJoCo macOS SDK](https://github.com/google-deepmind/mujoco/releases/tag/3.16.0) and [Python source](https://pypi.org/project/mujoco/3.16.0/#files), mounts the SDK read-only, builds with Apple Clang and detaches the disk image before installing. Apple Silicon uses the upstream arm64 wheel.

**Replay.** Linux x86-64 defaults to `--mode archive`, comparing with the supplied Linux trace. On ARM64 Linux, macOS and Windows, `--mode native` is the default. It verifies the reference file, executes its commands, saves the local trace, and replays that trace with the same strict checks. `compared_to_archive` exposes differences in actions, observations, rewards and verdicts. Floating-point results can vary across architectures. Keep `audit` on the recording host. Reference actions are excluded from policy scores.

If you move the checkout or switch architectures, extract a fresh copy and reinstall. Keep the previous run directory for comparison. For a model worker, see the [example configuration](../link/example.json) and [policy instructions](guide.md).
