# Evaluation and video

[简体中文](evaluation.zh-CN.md) · [Policy API](guide.md#integrating-a-policy) · [Example plan](../examples/eval.json)

Use the current source checkout. Run `bash install.sh` again to install the video dependency (PyAV). On Windows use `.\install.cmd` and replace `bash milli` with `.\milli.cmd` below. Start each run in a new directory.

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

Open **`runs/check/report.html`** locally. The example holds position for four control steps in each of three workcells. Only RJ45 requests RGB. These short checks exercise the interface and are ineligible for the scorecard.

```text
runs/check/
  report.html        offline player and episode list
  summary.json       coverage, failures and strict rates
  episodes.csv       one row per planned episode, with relative paths
  videos/
    global/rj45/seed-1000.mp4
    inputs/rj45/seed-1000/head.mp4
    inputs/rj45/seed-1000/left_wrist.mp4
  records/
    plan.json        frozen cases, seeds and encoding options
    manifest.json    episode index, status and evidence hashes
    raw/default/rj45-seed-1000/    original observations, states and verdict
    traces/rj45/seed-1000/         timeline, media checks and terminal.png
```

Keep the directory together. The player works offline with its adjacent `videos/` tree. Keep `records/` private during evaluation. It contains simulator state, logs and privileged geometry. Only process trusted plans, plugins, recordings and compiled models.

## Run a policy

Full-length `run`, `test` and `life test` commands write this layout automatically. A single `--frames` probe or `life demo` keeps its previous lightweight behavior unless you add `--videos`. Use `--raw-only --record` on a single run to keep the old flat HDF5 layout. A batch via `eval` always includes video.

```bash
bash milli run base/01-ac-n08 runs/left --hand left --agent ac_one:make --plugins examples --observation rgb_proprio --frames 2 --videos
bash milli audit runs/left
bash milli frames runs/left
```

For a registered full-budget evaluation, generate a plan from this checkout. Replace the hold policy with your own factory when ready.

```bash
bash milli score plan dev runs/plan --task 31 --arm ac --observation proprio
bash milli eval --plan runs/plan --out runs/dev31 --agent hold_policy:make --plugins examples --video-renderer mujoco --video-width 320 --video-fps 5
bash milli score report runs/plan runs/dev31 runs/scores --require-complete
```

For custom suites use `defaults` and `cases` as in [eval.json](../examples/eval.json). Each case overrides its defaults. Select `track` and specify `fixed` with `key`, `random` with `number`, or `life` with `task`. For the latter two, set `arm` and optionally `seed`. Omitted seeds are drawn once before the first episode. Set a distinct `variant` label or positive `repeat` index for repeated cases. The label does not change the renderer. CLI `--agent`, `--plugins` and `--input-cameras` override the plan. An optional top-level `checkpoint` identifier and `checkpoint_sha256` are declarations by the caller.

## CPU rendering for policy cameras

Industrial `run` and `test` accept `--render-threads N` (1–64, default 1). The fixed scorecard still requires one thread. Use multiple threads for diagnostics or custom evaluations. Supply `render_threads` in a fixed or random plan case, in industrial plan defaults, or in `milli_sim.environment(..., render_threads=4)`. Check `options.render_threads` in the launch record. Everyday tasks use `--threads` and review video uses `--video-threads`.

```bash
bash milli run base/01-ac-n00 runs/cpu4 --agent hold --frames 24 --record --observation rgb_proprio --hz 20 --width 320 --samples 4 --stride 4 --render-threads 4
bash milli audit runs/cpu4
bash milli python tools/test_render_cpu.py
bash milli python tools/bench_render_cpu.py runs/thread-test --task 1 --repeat 2
```

On Linux ARM64 the camera launcher pins the worker before starting Blender and forwards the job's thread count. Within the inherited CPU set, it checks CPU capacity, maximum frequency and Cortex-X925/A725 identifiers in order. It fills the fastest tier first and rotates by PID within a tier. Unknown topologies use the previous PID rotation. The parent policy and simulator keep their affinity.

For industrial camera workers, `MILLI_RENDER_AFFINITY=auto` prefers performance cores on ARM64. Use `performance` to try this on other Linux machines, `legacy` for PID rotation, or `inherit` for an externally managed CPU mask. `MILLI_RENDER_CPUS` sets the exact mask, e.g. `5-8`, independently of thread count. Check the local CPU topology and allocation first. This override cannot be combined with `inherit`.

The benchmark runs 1/2/4/8 threads and reverses order on the second pass. Use `--task 2` for USB-C. Optionally pass a comma-separated ordered list with `--cpus` to assign its first N entries to an N-thread run. Choose one logical CPU per physical core. Each 24-step hold episode captures 21 RGB images. The tool writes `comparison.json` with worker CPUs, per-frame renderer timings, warm and first-group times, episode duration, and image hashes. It compares raw pixels, action and observation digests and verdicts against the first single-thread pass and exits with an error on disagreement. Repeat on each target machine and Blender build.

## On-demand industrial RGB

For industrial `run` and `test` with `rgb` or `rgb_proprio`, opt in with `--on-demand` or use the boolean field `"on_demand": true` in a custom plan. Default runs retain full exposures. Everyday and registered scorecards do not support this mode.

```bash
bash milli run base/01-ac-n00 runs/lazy --agent demand_probe:make --plugins examples --observation rgb_proprio --frames 24 --hz 20 --width 320 --samples 4 --stride 4 --render-threads 8 --on-demand
bash milli record-info runs/lazy
bash milli audit runs/lazy
```

Keep the same stride, wait actions, chunks and horizon. The first pixel access renders the full group using state saved at the scheduled exposure. At stride 4, ticks 5 and 7 share the image from tick 4. Inspecting keys and reading state or time do not request pixels. Reset captures the first frame. Recordings also retain the terminal observation using the latest scheduled exposure.

Read arrays via `obs["images"][name]` inside the policy or skill callback. Images are a Mapping with read-only arrays. To keep inputs, copy the needed arrays or use `dict(obs["images"])` during that call. Previously unread keys expire on return. Direct `milli_sim.environment(..., observation="rgb_proprio", on_demand=True)` supports delayed access until reset or close. Use the CLI for audited recordings. Check custom depth sensors, wall-clock-sensitive policies and wrappers that serialize all views before adoption. Reading all frames may yield no speedup.

The CLI automatically records `milli-stream-2` with `exposure_mode=on-demand-v1`. Check for -1 in `data/image_index` before indexing RGB. A -1 means no image is attached to that step. `data/image_tick` holds source ticks. `report.json` lists image-bearing observation ticks in `exposure_ticks`. Event deliveries bind each accessed camera to a pixel digest. Audit replays every action, checks every packet, validates camera receipts and recomputes the verdict. Unrequested, unretained pixels are outside the sparse record, so its observation chain may differ from a dense one. Legacy recordings remain auditable.

Run `bash milli python tools/bench_exposure.py runs/pair --frames 24 --stride 4 --threads 8` in a fresh directory for a paired comparison. Add `--task 1 --frames 300 --read-every 20` in place of the frame limit for a longer probe. Also see `tools/test_demand_api.py`, `tools/test_demand_cli.py` and `tools/test_demand_record.py`.

## What the player shows

- **Inputs** come from the original RGB packets delivered to the policy or a routed skill. Set `--input-cameras head,left_wrist` to restrict delivery. By default the adapter receives all available views. A callable or policy object may define `milli_cameras(tick, available)` returning a sequence of camera IDs for that request. Log the selection here if your network uses a subset. MILLI cannot inspect internal model masks. A proprioception-only policy produces no input MP4. The original `observations.h5` may contain additional mounted sensors.
- **Global** uses a fixed review camera isolated from the policy. At reset and after every control step, MILLI stores the live MuJoCo integration state alongside the compiled model and changing geometry. It restores samples on a separate copy, checks state bytes, body poses and geometry, then renders without executing actions, advancing physics or interpolating poses. The timeline gives source ticks, simulation times and request-to-image mappings. The MP4 covers `[0,T)` with a separate exact terminal snapshot. A zero-time run has one display frame and zero simulated duration. H.264 is lossy. Use the HDF5 data for pixel comparisons.
- `--video-renderer auto` uses Cycles when the saved scene supports it, otherwise MuJoCo. Choose `mujoco` for fast review or `cycles` to require Cycles. Review defaults are `--video-width 1280 --video-fps 25 --video-samples 4 --video-threads 2`. Width must be a multiple of 16. The frame schedule selects recorded ticks at or before the requested sampling times and retains their timestamps. Video controls leave the policy sensor settings unchanged.

## Verify, repair or import

```bash
bash milli verify-export runs/check
bash milli export --resume runs/check --only missing-media
bash milli export --resume runs/check --only report
bash milli export --source native=runs/old --out runs/imported --input-cameras head,left_wrist
bash milli verify-export runs/imported --allow-incomplete
```

`verify-export` checks the evidence, decoded videos, timeline and indexes. `audit` separately re-simulates a native episode. Repair reuses frozen settings and verified raw recordings. It never calls the policy or fills in absent scores. Use a new run to change the plan. A failed task with a complete record is valid. Incomplete batch exports return exit code 2. Missing eligible scores leave the affected strict rate unknown, with coverage and bounds in `summary.json`.

Repeat `--source NAME=DIR` to compare old runs. Import copies records and leaves the originals intact. Only declare cameras for historical recordings when you know what the adapter received. An old action trajectory alone cannot supply a verified global video. Missing states or images remain explicit gaps. `--allow-incomplete` permits declared gaps while retaining integrity checks on existing evidence.
