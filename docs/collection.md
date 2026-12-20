# Batch data collection

[中文](collection.zh-CN.md) · [Random layouts](random-layouts.md) · [Robot interface](robot-interface.zh-CN.md)

`milli collect` creates a resumable random-layout dataset organised as **task → case → episode**. A case is one task and one registered robot. Every episode has a globally unique uint32 seed allocated and frozen by `collect plan`. Collection captures the normal public observation stream, actions, rewards, verdict and native report without adding training exports or success filtering.

## Quick start

From the installed checkout:

```bash
bash milli collect plan --config examples/collect.json --dataset runs/collect-demo
bash milli collect run --dataset runs/collect-demo --workers 2
bash milli collect verify runs/collect-demo
```

PowerShell:

```powershell
.\milli.cmd collect plan --config examples\collect.json --dataset runs\collect-demo
.\milli.cmd collect run --dataset runs\collect-demo --workers 2
.\milli.cmd collect verify runs\collect-demo
```

The example config uses the short `hold` diagnostic horizon so it finishes quickly; it is not a trained policy. Remove `horizon` from `defaults` for full task budgets. Replace `policy.agent` with your `module:factory` and point `policy.plugins` at the trusted plugin directory. A factory has the same contract as evaluation: it receives `env.interface()` and returns a callable, an object with `act`, or `(policy, skills)`.

## Config and seed allocation

```json
{
  "format": "milli.collect.config/1",
  "name": "demo",
  "policy": {
    "agent": "my_policy:make",
    "label": "my-policy",
    "plugins": "../plugins",
    "checkpoint": "run-001",
    "checkpoint_sha256": null
  },
  "defaults": {
    "observation": "rgb_proprio",
    "action": "joint",
    "hz": 20,
    "views": "mounted",
    "hand": "auto"
  },
  "tasks": [
    {
      "task": "industrial.rj45.port5/v1",
      "cases": [
        {"robot": "ac", "episodes": 4, "seed_start": 1000}
      ]
    },
    {
      "task": "life/lens",
      "cases": [
        {"robot": "piper", "seeds": [2000, 2001]}
      ]
    }
  ]
}
```

- `task` accepts the canonical full task ID (`industrial.rj45.port5/v1`, `life/lens`) or the public catalog short name (`rj45`, `lens`). The frozen plan stores both.
- Each task has one or more `cases`. Each case names a registered `robot` and its episodes. Repeating the same task and robot is allowed only with identical protocol/options; incompatible settings fail during planning.
- `seeds` lists explicit values. `seed_start` allocates consecutive values. With neither, `collect plan` draws unique values once and freezes them. Seeds are unique across the entire dataset, including different tasks and robots.
- Protocol defaults may be overridden per task (`options`) and per case (`options`). Recognised fields are `observation`, `action`, `hz`, `horizon`, `width`, `samples`, `stride`, `chunk`, `language`, `views`, `hand`, `posture`, `render_threads` and `on_demand`. Omit `horizon` for the task's full budget. `resolution` in episode metadata is derived from `width`.
- Task- and robot-specific constraints (such as allowed `hand` and `posture`) reject incompatible combinations during planning. Each case also freezes `robot_sha256` over the current robot model and assets; changing the model invalidates the old plan.
- `policy.checkpoint` and `policy.checkpoint_sha256` are recorded as metadata. `driver_sha256` is computed for the factory source in each worker.

## Commands and recovery

```bash
bash milli collect plan --config CONFIG --dataset DATASET
bash milli collect run --dataset DATASET --workers 4
bash milli collect run --dataset DATASET --resume --workers 4
bash milli collect run --dataset DATASET --resume --retry-failed --workers 4
bash milli collect verify DATASET
bash milli collect verify DATASET --allow-incomplete
```

- `plan` requires a new dataset directory. It atomically writes `collection.json` plus the initial derived indexes. `collection.json` is the immutable plan.
- `run` starts at most `--workers` independent processes; one process handles one episode. MILLI environments must not share a process across threads because native sessions change the working directory.
- A worker writes into `cases/<robot>/episodes/.staging/`, validates the self-contained `observations.h5` recording, writes `episode.json` last and atomically renames the staging directory to `000000`, `000001`, and so on.
- On a dataset that already contains episodes or staging data, plain `run` refuses to continue. Pass `--resume` to validate completed records, ignore them, recover stale staging as `interrupted`, repair derived indexes and continue pending episodes.
- `--retry-failed` requires `--resume` and retries only `error` and `interrupted` episodes. Each retry reuses the exact frozen seed. `no_layout` is deterministic for its seed and is preserved, not retried. The previous episode remains intact until the replacement attempt is finalized and atomically published (a `completed` replacement must pass recording verification first); invalid worker options, startup failures or failed swaps do not delete it. Stale staging or backups left by an interrupted replacement are reconciled on the next `--resume`, keeping the last published attempt authoritative.
- `--fail-fast` stops launching new episodes after the first non-completed outcome and terminates active workers, recording their staging as `interrupted`. The CLI exits non-zero when it aborts.
- A dataset lock prevents two mutating processes from writing the same dataset concurrently.

Status values:

| Status | Meaning |
| --- | --- |
| `completed` | The episode ran to termination or its configured budget and the recording passed self-contained `observations.h5` verification. A task verdict may still be strict pass or fail. |
| `no_layout` | `env.prepare(seed)` raised `NoLayout`. The seed is retained and can be diagnosed separately. |
| `error` | The worker caught a policy, environment or I/O exception. `error.json` records the type, stage, message and traceback. |
| `interrupted` | A worker died before publication, or stale staging was recovered. Seed and any partial evidence are retained. |

## Directory layout

```text
DATASET/
├── collection.json                  # frozen plan
├── dataset.json                     # derived manifest
└── tasks/
    └── <task-slug>/
        ├── task.json
        └── cases/
            └── <robot>/
                ├── case.json
                ├── index.json         # derived, rebuildable
                └── episodes/
                    ├── 000000/
                    │   ├── episode.json       # episode identity, status, verdict and artifact summary
                    │   └── observations.h5    # self-contained recording: observations, actions, rewards, images and metadata
                    └── 000001/
```

Task directory names are readable portable slugs plus a short digest of the canonical task ID, so they cannot collide across case folds or renames. Case directories use the registry robot ID. Episode directories use six-digit case-local indices; the seed is always read from the plan/index/metadata, not from the directory name.

`collection.json` contains the policy metadata, interface/catalog versions, task/case descriptors, robot model digests and frozen episode seeds. `dataset.json`, `task.json`, `case.json` and `index.json` are derived from the plan and episode metadata and are rebuilt by resume; `case.json` records the case `robot_sha256`. Unsupported extra files are rejected by `collect verify`.

A successful episode contains only `episode.json` and `observations.h5`. A failed episode contains `episode.json` and `error.json`; if the failure happened after the recording was finalized, the complete `observations.h5` is retained as evidence as well. Collection no longer emits companion files such as `episode.npz`, `launch.json`, `layout.json`, `interface.json`, `report.json` or `result.json`. The `milli test --record` flow keeps its existing outputs.

### `episode.json`

Every published episode has one uniform schema:

- `format`, `collection_sha256`, `task_id`, `catalog_id`, `domain`, `task_catalog_version`, `interface_version`
- `robot`, `case_id`, `case_sha256`, `episode_index`, `directory`, `seed`
- `status`, `error`, `strict`, `fault`, `steps`
- `protocol`: frozen observation, action, rate, stride, width, samples, chunk, language, views, hand, posture, render threads and on-demand settings
- `effective`: resolved posture, control hand, active/mounted arm sides, cameras, start, action dimension, resolution, observation/image rates and horizon
- `policy`: factory, label, plugins, checkpoint metadata and factory driver digest
- `counts`: steps, observations, actions, image sets and camera count
- `artifacts`: sorted file paths, SHA-256 digests and byte sizes for every other file in the episode directory (only `observations.h5` for a normal completed episode)

`observations.h5` is the single recording data file and carries everything needed for replay and review: `data/actions`, `data/rewards`, step-aligned `data/observations`, camera images under `data/images`, source ticks `data/image_tick` and step indices `data/image_index`, `data/terminated`, `data/truncated` and `data/query_tick`; `meta/interface` freezes the action contract, `meta/launch` records launch and policy metadata, `meta/events` stores policy queries and camera receipts, `audit/report` holds the native report (including the realized `random_layout` placement and protocol), `audit/observation_digests` stores the observation chain and `audit.attrs.strict` stores the strict verdict. Top-level `format` and `complete` attributes identify the stream format and integrity. Failed episodes contain `error.json`; partial/unfinished `.partial` files are not published.

## Verification

`collect verify` checks:

- plan schema, canonical task/robot registration, interface/catalog versions and portable collision-safe paths;
- exact directory layout and all derived task/case/index/dataset metadata;
- global seed uniqueness, contiguous episode indices and frozen protocol compatibility per case;
- every artifact size/SHA-256 and per-episode metadata identity;
- completed recordings directly from `observations.h5` (format and completeness, finite action/reward/observation values, action/reward/observation/image alignment, seed and protocol consistency, interface/launch/report metadata, policy queries and camera receipts, per-frame observation digest chain and pixel readback), without relying on any companion JSON or NPZ file;
- `NoLayout`, error and interruption metadata with their retained seeds and evidence.

`verify --allow-incomplete` permits planned episodes that have not run yet. A completed dataset may legitimately contain `no_layout`, `error` or `interrupted` episodes; check `counts` and each `episode.json` before training. `all_completed` is reported separately.
