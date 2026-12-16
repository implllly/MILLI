# MILLI on Windows x64

[中文说明](windows.zh-CN.md) · [Project home](../README.md) · [All commands and scoring](guide.md)

## Choose a download

| Download | Local prerequisites |
| --- | --- |
| [Windows x64 ZIP](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) | [uv](https://docs.astral.sh/uv/). Includes source, assets, 28 compiled observers and a hash manifest. |
| [Source ZIP](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) or Git checkout | uv, Visual Studio 2022 with Desktop development with C++, x64 MSVC and a Windows SDK. The Build Tools edition suffices. |

Use 64-bit Windows on an x86-64 CPU. Tested on Windows 11 in a Chinese locale. No WSL, Bash, Visual Studio IDE or GPU is required by the Windows ZIP. Keep several GB free for packages, caches and your data. The package release is v1.3.0. The underlying MILLI v1.0 registry, task IDs, instruction patch and `milli-1.0.0` scoring protocol remain unchanged.

## Install and run

1. If needed, install uv with `winget install --id astral-sh.uv -e` and open a **new** terminal. Alternatively, use the Python launcher `py` with Python 3.10 x64 for simulation plus 3.11 x64 for camera rendering, both with pip and venv.
2. Download the named ZIP above. Compare `Get-FileHash .\MILLI-v1.3.0-windows-x64.zip -Algorithm SHA256` with the [published SHA-256 file](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt). The automatic GitHub source snapshots contain only source and assets.
3. Extract to a short writable path. Open PowerShell inside the extracted folder containing `install.cmd`. Use a fresh folder instead of overwriting a previous installation.

```powershell
.\install.cmd
.\milli.cmd demo runs\first
.\milli.cmd render runs\usb
.\milli.cmd record-info runs\usb
```

The first install obtains pinned wheels and may download the Python interpreters. It checks native file hashes, MuJoCo headers, all DLL exports and the task registry, then tests the HDF5 recorder on two hold actions. Expect `strict: false` for that hold and `Physics and capture OK`. Simulation runs offline after setup. Use `.\install.cmd --physics-only` to skip the separate Blender environment. Run the full installer to add it later. Do not move installed Python environments between machines or operating systems.

### Read one successful and one failed run

* **Bridge lift.** The default demo executes 1,963 archived commands. Open `runs\first\verdict.json` and check `steps`, `observed_checks` and `strict`. The Windows 11 validation passed all 11 checks.
* **Ethernet.** Run `.\milli.cmd demo runs\rj45 --number 1`. In the supplied example the plug stays in the port and the terminal reward is 1. The physical checks reject a loss of controlled contact. Inspect `failed` and `strict` even when the reward is positive.
* **Camera capture.** Open `runs\usb\frames\` for AC-One head, left-wrist and right-wrist PNGs exported from `observations.h5`. This is a short camera test. Use a fresh output name on every run.

The default Windows demo verifies the source file hash, executes fixed commands from the recorded start and saves a new `episode.npz`. It runs the original exact audit again on that local file. The top-level verdict is computed from the local run. `replay` describes the local audit. `compared_to_archive` separately compares actions, checks, rewards and observation hashes with the historical Linux example. A different CPU, compiler or math library can change the least significant bits, contact evolution or even the outcome. A disagreement stays visible. The demo never substitutes the archived score. Fixed actions have no policy score.

Choose `--mode archive` to require the original byte-level comparisons on any supported OS, or `--mode native` to generate and audit a native trace. Auto uses archive on Linux x86-64 and native on Linux ARM64, macOS and Windows. Normal `audit` of your own recording always retains the exact checks. Perform it in the recording environment.

## Work with your own policy

Use the [evaluation guide](evaluation.md) for batch runs. Try `.\milli.cmd eval --plan examples\eval.json --out runs\check` from the current checkout and open `runs\check\report.html`.

```powershell
.\milli.cmd tasks
.\milli.cmd cases --number 2 --arm piper
.\milli.cmd python examples\environment.py
.\milli.cmd run base/31-ac-n00 runs\probe --agent hold_policy:routed --plugins examples --frames 3 --record
.\milli.cmd audit runs\probe
.\milli.cmd python link\check_link.py runner --workcell engine
```

Case keys always use forward slashes. The supplied worker holds position. It demonstrates a separate Python model process with the specific PiPER input signature. Only load trusted adapters.

```powershell
$env:MILLI_POLICY_CONFIG = (Resolve-Path .\link\example.json).Path
.\milli.cmd run usb_c/common/00/piper runs\link --agent milli_link:make --observation rgb_proprio --hz 50 --frames 2 --stride 2 --record
.\milli.cmd frames runs\link
Remove-Item Env:MILLI_POLICY_CONFIG
```

## Score a partial submission

Use a new directory. Without `--frames`, the following stationary policy runs the full budget of one of four planned cases. One failure and three missing cases is the expected result. The CMD redirection keeps the receipt in UTF-8 on older PowerShell versions.

```powershell
.\milli.cmd score plan dev runs\plan --task 31 --arm ac --observation proprio
.\milli.cmd run base/31-ac-n00 runs\entries\first --agent hold_policy:make --plugins examples --label hold-v1 --raw-only --record
cmd.exe /d /c ".\milli.cmd audit runs\entries\first > runs\entries\first\audit.json"
.\milli.cmd score report runs\plan runs\entries runs\scores --require-receipts
```

## Troubleshooting

* If `uv` is missing, open a new terminal and verify `uv --version`. The launcher also supports `py -3.10` and `py -3.11` if uv is absent. No PowerShell execution-policy change or environment activation is needed.
* A modified observer, mismatched MuJoCo or damaged DLL fails verification. Re-extract a verified ZIP. To build your edits, use `.\install.cmd --rebuild` from the source tree with C++ tools installed. Close all processes using those DLLs before rebuilding.
* For dependency download failures, rerun the same installer after checking access to GitHub and your package index. If needed, set `UV_DEFAULT_INDEX` to the trusted Python mirror you normally use.
* Use `.\milli.cmd check-tasks` for 33 tasks and four extra configurations. Each check resets, executes one action and reads a terminal verdict. It does not measure the success rate of a controller.
