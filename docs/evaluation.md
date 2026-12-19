# Evaluation and video

[简体中文](evaluation.zh-CN.md) · [Policy API](guide.md#integrating-a-policy) · [Example plan](../examples/eval.json)

## Unified five-capability evaluation

`milli-63-v2` covers 33 industrial and 30 Everyday tasks in one catalog, plan, and scorecard. The domain is a reporting field. AC-One covers all 63 tasks. PiPER, L5 and Panda each cover 34. The other nine platforms each cover all 30 Everyday tasks. The 435 supported task–robot pairs retain their native start states and budgets. Protocol v2 derives strict success from the physical criteria. The original verdict remains available for comparison.

| Capability | Industrial tasks | Everyday tasks | Total |
|---|---:|---:|---:|
| Mounting | 23 | 8 | 31 |
| Insertion | 19 | 24 | 43 |
| Locking | 19 | 9 | 28 |
| Loosening | 4 | 9 | 13 |
| Inspection | 7 | 2 | 9 |

Use the installed checkout. On Windows replace `bash milli` with `.\milli.cmd`. This example runs a stationary policy to exercise the evaluation interface.

```bash
bash milli score catalog --unified
bash milli score plan unified runs/plan63 --arm ac --episodes 1 --seed 0 --observation proprio
bash milli score verify runs/plan63
bash milli eval --plan runs/plan63 --out runs/eval63 --agent hold_policy:make --plugins examples --video-renderer mujoco
bash milli verify-export runs/eval63
bash milli score report runs/plan63 runs/eval63 runs/scores63 --require-complete
```

For a vision policy create a fresh plan with `--observation rgb_proprio` and use your policy factory and plugins directory. RGB plans bind the visual profile and lighting seed. Declare control, action and camera settings at plan creation. `--views mounted` uses all onboard cameras. `--views active` restricts AC-One to the head and the selected wrist for a single-arm action. Single-arm models expose `head` and `wrist`. All policy images use a 4∶3 aspect ratio. Use the full horizon. Short diagnostic captures cannot enter this scorecard.

- The default selects AC-One and one seed per task. For ten trials per task use `--episodes 10 --seed 100`, giving seeds 100–109 and 630 planned episodes on AC-One. Seeds are replay keys within a task and robot. Industrial tasks 06 and 07 use their required handoff starts. Other tasks start at home.
- Repeat `--task` to combine tasks such as `--task 2 --task life/lens`. Select a subset using `--capability locking` or `--domain everyday`. Unsupported explicit task–robot pairs fail validation. Compare methods using the same plan, camera selection and distinct output folders with `score report ... --compare SECOND_RUN`.
- `plan.json` binds the rules, two tables and `robot_sha256`. The robot digest covers the registered configuration, shared model and control code, and model assets. `cases.csv` lists applicable skills per episode. `rules.csv` gives each task’s evidence fields, thresholds, units, time windows and prerequisites. Keep all three files together.
- In `episodes.csv`, `strict` is the v2 verdict and `native_strict` is the native result. Open an episode in `report.html` to inspect individual conditions. Raw reports, rewards and policy observations retain their original semantics.
- Each task declares applicable capabilities, quality conditions, external verification and validity checks. A valid strict pass requires every applicable condition. A robot pulling a part or operating a probe demonstrates inspection. The simulator's RJ45 pull is external verification. The RJ45 insertion depth and latch angles are scored separately.
- `PASS` and `FAIL` are measured outcomes. `NOT_REACHED` counts as an end-to-end failure. `reached_rate` reports the conditional rate among measured stages. `N/A` is excluded. `UNKNOWN` and `INVALID` retain their planned weight, suppress affected rates and produce bounds. Invalid physics is never a policy failure.
- In `summary.json`, `milli.groups` reports `overall.rate` as the task-macro strict rate. Each capability averages the success rates of applicable tasks equally. For complete full-budget groups with all five capabilities, `milli_score` is 100 times the mean of the five rates. Report task coverage when comparing subsets. Diagnostics, defective fixtures and examples cannot supply a full score. `score report ... --require-complete` checks scoring coverage. Use `verify-export` for media and evidence integrity and `audit` for native physics replay.
- Run `bash milli score rescore runs/eval63 runs/compare-v2` to apply native, v1 and v2 criteria to the same measurements. This compares scoring rules without replaying actions. See the [protocol reference in Chinese](protocol-v2.zh-CN.md).
- The 934 runnable registered Industrial cases use the same robot implementation as seeded Industrial and Everyday evaluations. Their fixed schedule remains a separate suite. Generate fresh plans and recordings for `milli-2.0.0`. Verification requires the current runner, `milli.robot/1`, model digest and scoring rules. Earlier recordings need their original checkout.

## Running a policy and exporting video

Use the current source checkout. Run `bash install.sh` again to install the video dependency (PyAV). On Windows use `.\install.cmd` and replace `bash milli` with `.\milli.cmd` below. Start each run in a new directory.

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

Open **`runs/check/report.html`** locally. The example holds position for four control steps in each of three workcells. Only RJ45 requests RGB. These short checks exercise the interface and are ineligible for the scorecard.

```text
runs/check/
  report.html        offline player and episode list
  evaluation.json    v2 scores, pass conditions, measurements and failure reasons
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

Keep the directory together. The player works offline with its adjacent `videos/` tree. Include `evaluation.json` for the detailed report link. Keep `records/` and the detailed report private during evaluation. They contain privileged measurements. Only process trusted plans, plugins, recordings and compiled models.

## Reading evaluation.json

Protocol v2 writes `evaluation.json` directly under `--out` when `milli eval` finishes the batch. Find its path in the terminal's `evaluation` field or follow the **Evaluation JSON** link in the offline player. The file covers the tasks in this plan, including interrupted episodes. During a run, use `summary.json` to follow progress.

| Question | Where to look |
|---|---|
| What was evaluated? | `schema_version` is `milli.evaluation/2` and `protocol` is `milli-63-v2`. Under `summary`, read `tasks`, `planned` and `scored` for the number of tasks, planned episodes and known strict outcomes. |
| What were the scores? | Read `summary.scorecard.groups[]` for `milli_score`, `dimension_scores`, `coverage`, `strict_rate` and `by_task[task].task_score`. Each episode contains `episode_score`. Each check has `points`, `credit_basis` and `formula`. |
| What passed? | Each `summary.groups[]` entry retains v2 capability rates, `gates`, task-macro strict success in `overall.rate` and the historical five-rate average in `milli_score`. |
| What happened in an episode? | Look up an ID such as `rj45/seed-1000` in `episodes`. Read `strict`, `dimensions`, `gates` and `outcome_reason`. The `failure_reasons` map covers failed checks only. |
| Why did a check fail? | For example, inspect `episodes["rj45/seed-1000"].checks.pins`. Read `group` for the owner, `requirement` for the threshold or event condition, `unit` and `window` for units and timing, `actual` for readings keyed by source field, and `status`, `reason` and `blocked_by` for the decision and its prerequisites. |

RJ45's `pins` belongs to `insertion`. Each of eight contact forces must exceed 0.01 N and incorrect contacts must stay at or below 0.01 N. Once tested, a reading of 0 in `actual["detail.pin_min"]` fails the minimum force condition. If the plug never reached the inspection depth, check `blocked_by` for `audit_depth`.

The episode's `measurements` include extra raw fields. Some fields may retain initialization values after an early stop. Use each check's `status` and `actual` for interpretation. Event-only observers retain booleans. A missing numeric reading stays missing. `actual: null` means no fields were available. Everyday records runtime faults separately from deliberate demo mistakes.

A `NOT_REACHED` stage may still have partial readings. `N/A` means inapplicable, `UNKNOWN` means insufficient evidence and `INVALID` indicates an invalid result. Incomplete evidence withholds affected scores. Diagnostic runs show preview scores. For groups differing only in image stride, `summary.scorecard.mixed_preview` provides a separate diagnostic view.

### Contact, repeat visits and dwell times

| Task | Strict acceptance window |
|---|---|
| 01 · RJ45 | At depths in [0, 11.65) mm both fingers must exceed 0.01 N. One finger may dip for ≤0.025 ms per event and ≤0.25 ms total. Both fingers must grip on the immediately preceding and following in-window samples. Depth must never decrease across those steps. All eight pins, latch and 2→5 N pull remain independent checks. |
| 13, 14 · Spring terminals | From lift until depth first exceeds 4 mm, at most one face may fall to ≤0.13 N for ≤0.60 ms per event and ≤1.20 ms total, with recovery. Losses crossing entry count in full against the <0.41 ms limit that also applies after entry. Pre-entry samples still count toward the carry budget. Withdrawal requires continuous grip from regrasp to return. |
| 15, 17 · Bearing and circlip | Require three-pad support for the first 105 ms after release. Until tool withdrawal, one pad may then dip to ≤0.075 N for ≤0.10 ms per event and ≤0.20 ms total, with recovery. Load balance, pose, clearance and final independent support remain mandatory. |
| 30 · Gauge inspection | Accept only 012, 0012, 0112 or 0122. A lift >4.5 mm separates visits. Each visit must satisfy targeting and 80 ms of stable contact, including the repeat. Peak force must stay <0.665 N. |
| E13–E16 · Cabinet and chest | After a valid key turn, keep the door or lid at ≥40° for 0.30 s continuously. Supporting it or removing the key is allowed. Each loose item must stay at least partly inside and clear of the desk throughout the episode. |
| E17 · Ear tip | Hold the bud with both fingers and lift the engaged tip >6 mm clear of all external contacts for 0.24 s. The first qualifying sample starts the clock at zero. An interruption resets it. |

RJ45 uses grip recovery and insertion depth to detect loss of control. There is no separate lateral slip threshold. The official time limit for task 26 remains 15 s.

Generate plans with the current `rules_sha256`. When an old summary cannot establish a revised condition, its check is `UNKNOWN`. For example, minimum grip force cannot determine the duration of a dip. Replay with the corresponding physics model or collect a new episode for missing measurements. Archived results retain their original meaning.

### Process points

The scorecard opens first in `report.html`. Choose a group and task, then select a bar to inspect a rollout or watch replay. The `milli.points/1` scoring layer preserves the v2 strict verdict and success rate.

Reports open in English. The language menu also offers Simplified Chinese, Japanese, Korean, French, German and Spanish. Technical criteria and formulas appear in English or Simplified Chinese. Fonts and translations work offline.

1. **Episode score.** Average checks within each applicable skill and weight the skills equally. Combine 80% skills with 20% operations, which average task quality and external verification checks. Skills receive the full weight when there are no operation checks.
2. **Task score.** Average the episodes for one task under one protocol.
3. **MILLI score.** Within each task, combine each applicable skill with operations using the same weights. Average these results equally across applicable tasks for each skill, then equally across covered skills. A single task receives its task score. Compare only matching protocols and coverage.

Passed checks earn 100 points. Unreached checks and failed event flags earn zero. Reliable numeric shortfalls earn up to 95 points. A positive minimum uses the observed fraction of the target. A nonnegative upper limit deducts the relative excess from 1. Clamp ratios to [0,1] and use the weakest term for conjunctions. See each check for the exact formula. The highest [action milestone](../milli_eval/points.py) caps each component to avoid credit for the resting pose. Motion safety stops score zero. Validity and motion safety checks carry no points. Invalid, excluded or incomplete episodes have no total. Use full-budget groups for comparisons.

Use `bash milli export --resume runs/check --only report` to rebuild the report for a current bundle, preferably on a copy. This updates reports and checks media without calling the policy. Run `bash milli verify-export runs/check` to check the result against the evidence.

## Run a policy

Full-length `run`, `test` and `life test` commands write this layout automatically. Single `--frames` probes and `life demo` produce lightweight output unless you add `--videos`. Use `--raw-only --record` for a flat directory with HDF5 data. A batch via `eval` always includes video.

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

Industrial `run` and `test` and Everyday `life test` accept `--render-threads N` (1–64, default 1). Fixed and unified scorecard plans use one policy render thread. For diagnostics and custom evaluations set `render_threads` in plan defaults, an individual case, or `milli_sim.environment(..., render_threads=4)`. Check `options.render_threads` in the launch record. `--video-threads` controls review videos independently.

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

For Industrial and Everyday evaluations with `rgb` or `rgb_proprio`, opt in with `--on-demand` or use the boolean field `"on_demand": true` in a custom plan. Default runs retain full exposures. Registered scorecards use full exposures.

```bash
bash milli run base/01-ac-n00 runs/lazy --agent demand_probe:make --plugins examples --observation rgb_proprio --frames 24 --hz 20 --width 320 --samples 4 --stride 4 --render-threads 8 --on-demand
bash milli record-info runs/lazy
bash milli audit runs/lazy
```

Keep the same stride, wait actions, chunks and horizon. The first pixel access renders the full group using state saved at the scheduled exposure. At stride 4, ticks 5 and 7 share the image from tick 4. Inspecting keys and reading state or time do not request pixels. Reset captures the first frame. Recordings also retain the terminal observation using the latest scheduled exposure.

Read arrays via `obs["images"][name]` inside the policy or skill callback. Images are a Mapping with read-only arrays. To keep inputs, copy the needed arrays or use `dict(obs["images"])` during that call. Previously unread keys expire on return. Direct `milli_sim.environment(..., observation="rgb_proprio", on_demand=True)` supports delayed access until reset or close. Use the CLI for audited recordings. Check custom depth sensors, wall-clock-sensitive policies and wrappers that serialize all views before adoption. Reading all frames may yield no speedup.

The CLI automatically records `milli-stream-2` with `exposure_mode=on-demand-v1`. Check for -1 in `data/image_index` before indexing RGB. A -1 means no image is attached to that step. `data/image_tick` holds source ticks. `report.json` lists image-bearing observation ticks in `exposure_ticks`. Event deliveries bind each accessed camera to a pixel digest. Audit replays every action, checks every packet, validates camera receipts and recomputes the verdict. Unrequested, unretained pixels are outside the sparse record, so its observation chain may differ from a dense one.

Run `bash milli python tools/bench_exposure.py runs/pair --frames 24 --stride 4 --threads 8` in a fresh directory for a paired comparison. Add `--task 1 --frames 300 --read-every 20` in place of the frame limit for a longer probe. Also see `tools/test_demand_api.py`, `tools/test_demand_cli.py` and `tools/test_demand_record.py`.

## What the player shows

- **Inputs** come from the original RGB packets delivered to the policy or a routed skill. Set `--input-cameras head,left_wrist` to restrict delivery. By default the adapter receives all available views. A callable or policy object may define `milli_cameras(tick, available)` returning a sequence of camera IDs for that request. Log the selection here if your network uses a subset. MILLI cannot inspect internal model masks. A proprioception-only policy produces no input MP4. The original `observations.h5` may contain additional mounted sensors.
- **Global** uses a fixed review camera isolated from the policy. At reset and after every control step, MILLI stores the live MuJoCo integration state alongside the compiled model and changing geometry. It restores samples on a separate copy, checks state bytes, body poses and geometry, then renders without executing actions, advancing physics or interpolating poses. The timeline gives source ticks, simulation times and request-to-image mappings. The MP4 covers `[0,T)` with a separate exact terminal snapshot. A zero-time run has one display frame and zero simulated duration. H.264 is lossy. Use the HDF5 data for pixel comparisons.
- `--video-renderer auto` uses Cycles when the saved scene supports it, otherwise MuJoCo. Choose `mujoco` for fast review or `cycles` to require Cycles. Review defaults are `--video-width 1280 --video-fps 25 --video-samples 4 --video-threads 2`. Width must be a multiple of 16. The frame schedule selects recorded ticks at or before the requested sampling times and retains their timestamps. Video controls leave the policy sensor settings unchanged.

## Verify, repair or import current runs

```bash
bash milli verify-export runs/check
bash milli export --resume runs/check --only missing-media
bash milli export --resume runs/check --only report
bash milli export --source native=runs/raw --out runs/imported --input-cameras head,left_wrist
bash milli verify-export runs/imported --allow-incomplete
```

`verify-export` checks the evidence, decoded videos, timeline and indexes. `audit` separately re-simulates a native episode. Repair reuses frozen settings and verified raw recordings. It never calls the policy or fills in absent scores. Use a new run to change the plan. A failed task with a complete record is valid. Incomplete batch exports return exit code 2. Missing eligible scores leave the affected strict rate unknown, with coverage and bounds in `summary.json`.

Repeat `--source NAME=DIR` to compare raw recordings from the current build. Import copies records and leaves the sources intact. Only declare cameras that the adapter received. Action data alone cannot supply verified global video. Missing states or images remain explicit gaps. `--allow-incomplete` permits declared gaps while retaining checks on existing evidence.
