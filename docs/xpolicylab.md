# Run MILLI as an XPolicyLab benchmark

[简体中文](xpolicylab.zh-CN.md) · [Policy options](../examples/xpolicylab/README.md) · [Tested XPolicyLab revision](https://github.com/XPolicyLab/XPolicyLab/tree/4973a1a674081d36e87e2840e10fa335c0a0fe4c)

Use the policy's own `eval.sh` with the first argument `MILLI`. The server runs in the policy environment. MILLI runs the simulation, records the evidence and verifies each episode. Other MILLI agents do not require XPolicyLab.

## Install from the MILLI directory

Use sibling checkouts named `MILLI` and `XPolicyLab`. A new workspace is easiest. Skip the clone for an existing compatible checkout.

```bash
bash install.sh
git clone --filter=blob:none --no-checkout https://github.com/XPolicyLab/XPolicyLab.git ../XPolicyLab
git -C ../XPolicyLab sparse-checkout init --cone
git -C ../XPolicyLab sparse-checkout set client_server utils policy scripts
git -C ../XPolicyLab checkout 4973a1a674081d36e87e2840e10fa335c0a0fe4c
bash milli xpl setup --dry-run
bash milli xpl setup
bash milli xpl setup --check
```

Setup installs the client in MILLI's virtual environment and registers the workspace locally.

| Location relative to the workspace | Purpose |
| --- | --- |
| `env_cfg/` | Four robot layouts, one simulator slot and the runtime robot registry |
| `scripts/eval_policy.sh` | Routes the benchmark name to the MILLI client |
| `XPolicyLab/utils/robot/_robot_info.json` | Makes training dimensions match the runtime |
| `XPolicyLab/utils/data_loader.py` | Registers MILLI as a reader of the xspark v1.0 trajectory format |
| `data/MILLI/<dataset>/<configuration>/` | Standard trajectories, source digests and held-out layouts after export |

The last two registration edits are local to the adjacent XPolicyLab checkout. Inspect them with `git -C ../XPolicyLab diff`. Upstream policy and launch scripts stay unchanged. Repeating setup retains matching entries. Conflicting definitions stop installation. For an existing Bash dispatcher, review it and use `bash milli xpl setup --chain` to prepend the MILLI route while retaining other benchmarks. If you manage the dispatcher yourself, forward MILLI arguments to [eval_policy.sh](../examples/xpolicylab/eval_policy.sh). On Linux, install the system OSMesa runtime for headless rendering or set a supported `MUJOCO_GL` backend.

## Run the native launcher

The upstream demo needs Conda. Install the policy dependencies once in an isolated environment, and make sure the evaluation environment has PyYAML. Both can use the same environment for the demo. The simulator always uses `MILLI/.venv`.

```bash
conda create -n milli-demo python=3.10 pip -y
conda run -n milli-demo python -m pip install ../XPolicyLab
MILLI_XPL_FRAMES=2 MILLI_XPL_OBSERVATION=proprio MILLI_XPL_OUT="$PWD/runs/native-demo" \
  bash ../XPolicyLab/policy/demo_policy/eval.sh MILLI lens demo milli_dual6 joint 0 0 0 milli-demo milli-demo
bash milli xpl results --out runs/native-demo
bash tools/check_xpl_native.sh milli-demo milli-demo runs/native-suite
```

The last command starts another server and checks two tasks with two seeds each. These short runs test the interface. Their `success_rate` stays null. Full-budget results are published in `summary.json`, `episodes.csv`, `eval/evaluation.json` and `eval/report.html`. Use a fresh output directory. Without a manifest the seed selects a layout. Set `MILLI_XPL_MANIFEST` to the matching export when testing a held-out split.

## Discover tasks and prepare data

```bash
bash milli xpl tasks
bash milli xpl plan --arm ac --env_cfg_type milli_single6 --tasks all --out runs/single.json
bash milli xpl plan --arm ac --env_cfg_type milli_dual6 --tasks all --out runs/dual.json
bash milli python tools/xpl_catalog.py --compatibility
bash milli xpl inspect --policy_name ACT --ckpt_name lens40
```

The registry contains 33 industrial and 30 Everyday tasks. AC-One covers 9 single-arm and 54 dual-arm tasks. Run separate servers for models that choose weights by task. Instruction-conditioned policies may reuse a server with `MILLI_XPL_TASKS=lens,ffc` and `MILLI_XPL_SEEDS=20,21`. The client resets the policy for every episode. Batch RPC uses one slot with `env_idx=0`. Check the [task and scoring guide](xpl-tasks.md) and [adapter constraints](xpl-compatibility.md) before launching a new model. An adapter can depend on a specific environment, action representation, sensor or external service.

Set `MILLI_XPL_DEMOS` to a demonstration root containing `catalog/`, `industrial/` and `everyday/`. Export under a fresh dataset name for each action space. Use your policy's own environment for processing and training. For example, with ACT installed and the policy environment activated:

```bash
bash milli xpl export --source "$MILLI_XPL_DEMOS/everyday" --task_name lens --ckpt_name lens40 --count 40
(
  cd ../XPolicyLab/policy/ACT
  export PYTHONPATH="$(cd ../../.. && pwd):$(cd ../.. && pwd)"
  bash process_data.sh MILLI lens40 milli_dual6 joint
  # Run on a GPU only when training is intended.
  # bash train.sh MILLI lens40 milli_dual6 joint 0 0
)
```

The [action converter](xpl-actions.md) supports AC-One Everyday dual-arm recordings and M3 right-arm ready-start demonstrations 04, 05 and 08. It derives absolute TCP targets with forward kinematics for `--action_type ee`. Seven-joint evaluation layouts do not imply compatible source demonstrations. The optional split-aware ACT and DP trainers use dual-arm joint data. Native policy scripts choose their own training and validation split.

## Connect to an existing service

In terminal one, start the official demo. It returns two zero joint targets per request for simulation checks only.

```bash
PYTHONPATH="$PWD/.." .venv/bin/python -u ../XPolicyLab/setup_policy_server.py \
  --config_path ../XPolicyLab/policy/demo_policy/deploy.yml --host 127.0.0.1 --port 19000 \
  --overrides bench_name=MILLI env_cfg_type=milli_single6 action_type=joint
```

In terminal two, run a short single-arm RJ45 episode. Leave the service running. Use a fresh output directory for each run.

```bash
export MILLI_XPL_URL=ws://127.0.0.1:19000
bash milli run base/01-ac-n00 runs/xpl-check --agent milli_xpl:make --observation proprio --frames 3 --record
bash milli audit runs/xpl-check
```

A full MILLI installation can also exercise fixed, random and Everyday scenes in a single evaluation. Open `runs/xpl-suite/report.html` afterwards.

```bash
bash milli eval --plan examples/xpolicylab/eval.json --out runs/xpl-suite --video-width 320 --video-fps 10
bash milli verify-export runs/xpl-suite
```

## Use trained weights

1. Install the selected policy and load its weights in the server environment according to its README. For a sparse checkout add the policy with `git -C ../XPolicyLab sparse-checkout add policy/<name>`. Start its `setup_eval_policy_server.sh` or the common `setup_policy_server.py`. Match the robot, controlled side, camera setup, command frequency, frame and gripper units to the checkpoint. The example configs supply runtime dimensions only.
2. Set `MILLI_XPL_URL` to the trusted server (default `ws://127.0.0.1:19000`). Each server admits one live connection and binds to the first `MILLI_XPL_EVALUATION_ID` (default `milli`). Keep this ID for successive episodes. Each gets a random trial ID. Use separate servers for concurrent workers. The connection retry budget `MILLI_XPL_CONNECT_TIMEOUT` defaults to 30 seconds and the per-request timeout `MILLI_XPL_TIMEOUT` to 120 seconds.
3. Use `run`, `test`, `life test` or `eval`. With `milli_xpl:make`, MILLI calls `update_obs` and `get_action` once per action chunk. Use `milli_xpl:stream` to send every control observation as in the upstream demo, requesting a new chunk only when the queue empties. MILLI then counts observation-only calls as queries too. Both modes validate the full reply and execute at most its first `--chunk` steps without interpolation. Each episode starts with `reset` and ends with `trial_end` on normal completion. Errors propagate and the connection closes.

## Data contract

- Send only `instruction`, `additional_info.frequency`, `vision` and `state`. Supported profiles are `rgb_proprio`, `proprio` and `rgb`. Privileged mode is rejected. Layouts, seeds, simulator truth, rewards, setpoints and review views stay with MILLI.
- `vision[camera].color` carries the original HWC uint8 RGB. Head maps to `cam_head`. Single-arm wrist maps to `cam_wrist`. Dual wrists map to `cam_left_wrist` and `cam_right_wrist`. When AC-One controls one chain, only that wrist maps to `cam_wrist`. The other retains its side when visible. Missing views are never synthesized. Select original sensor names with `input_cameras` in the plan.
- Use `control_hand` and action width to choose `milli_single6`, `milli_single7`, `milli_dual6` or `milli_dual7`. The number counts joints per arm. Three views can accompany a single chain. Dual keys carry `left_` and `right_` prefixes, packed left first.
- `--action joint` uses XPolicyLab `action_type=joint`. Each arm block contains `arm_joint_state` in absolute radians followed by `ee_joint_state` in metres of total opening. No jaw normalization or motor conversion is applied.
- `--action pose_base` uses `action_type=ee` with `ee_pose` and total opening. Position is in metres. The adapter reorders XPolicyLab wxyz and MILLI xyzw quaternions. Both domains use the active arm’s fixed base frame.
- Return a sequence of action dictionaries or a numeric matrix. Empty chunks, malformed keys, wrong shapes, nonfinite numbers, non-unit quaternions and out-of-bounds commands fail the rollout. Denormalize predictions on the server. Use absolute targets. Set the batch flag in deploy.yml for batch RPC or select a trusted local deploy.py loop.

## ACT conversion, training and closed-loop evaluation

Run from MILLI on a GPU worker after setup. Set `ACT_PYTHON` to an interpreter with the [ACT dependencies](../examples/xpolicylab/README.md). Set `EVERYDAY` to the folder containing `manifest.json` and `lens/raw`. Use a fresh dataset name and output directory.

```bash
export MILLI_VISUAL_PROFILE=realistic
settings=(--bench_name MILLI --policy_name ACT --task_name lens --ckpt_name lens-new
          --env_cfg_type milli_dual6 --action_type joint --seed 0)
bash milli xpl convert "${settings[@]}" --source "$EVERYDAY" --count 40
bash milli xpl train "${settings[@]}" --epochs 32 --batch_size 4 --chunk_size 10
bash milli xpl eval "${settings[@]}" --episodes 1 --threads 14 --out runs/lens-new
bash milli life audit runs/lens-new/eval
"$ACT_PYTHON" tools/check_xpl_replay.py runs/lens-new/eval --out runs/lens-new/replay.json
```

1. `convert` takes the first 40 dual-arm AC-One lens demonstrations in manifest order and reserves the remaining 10 for evaluation. Each 100 ms interval pairs the initial synchronized RGB and measured state with the last 50 Hz absolute command. This preserves the target but loses intermediate motion. It produces standard XPolicyLab HDF5, runs the official ACT `detr/process_data.py` and checks seeds, layouts, every state and action, and sampled RGB frames from each camera.
2. `train` uses upstream `ACTPolicy`, `EpisodicDataset` and `get_norm_stats` with a MILLI training loop. Only the first 32 episodes contribute to normalization and gradient updates. Validation uses normalized L1 on three fixed windows from each of eight trajectories. The final epoch, statistics and deployment configuration are saved. ACT predicts ten steps and its temporal ensemble emits one command per query.
3. `eval` checks weights and manifest, starts the official `setup_policy_server.py`, runs native MILLI scoring and verifies the export. Defaults are the first held-out layout, full task budget, 10 Hz and 640×480 at one sample per pixel. Training images use four samples per pixel with video and JPEG compression. Use `--frames` for diagnostics only. `--episodes` takes the first N held-out seeds. A custom `--plan` controls its own seed selection.
4. See `eval/report.html` and `eval/episodes.csv` for task outcomes. `life audit` replays the recorded commands in physics. `check_xpl_replay.py` repeats inference on a GPU from lossless observations and compares every 14-D command in order. Pass a zero-based `--case` to select an episode. Read `functional_status` for each task outcome. The benchmark reports safety separately from functional success and the five capability scores.
