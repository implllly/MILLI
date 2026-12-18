# Testing on fresh layouts

[中文](random-layouts.zh-CN.md) · [Task numbers](tasks.md) · [Frozen case guide](guide.md) · [Runnable example](../examples/random_layouts.py)

Install from the current checkout with `bash install.sh` or `.\install.cmd`. Use a new directory for every run. Registered Industrial, random Industrial and Everyday all use `milli.robot/1`.

## Quick check

A full `test` writes [global and input videos](evaluation.md) automatically. Its raw files live in `records/raw/<variant>/<episode>/`. Add `--videos` to the short checks below to request the same output.

```bash
bash milli test 1 runs/new --arm ac --agent hold --frames 2 --record
bash milli audit runs/new
bash milli record-info runs/new
bash milli python examples/random_layouts.py
```

```powershell
.\milli.cmd test 1 runs\new --arm ac --agent hold --frames 2 --record
.\milli.cmd audit runs\new
.\milli.cmd record-info runs\new
.\milli.cmd python examples\random_layouts.py
```

The hold probe is expected to fail the assembly test. `verified` means the saved episode replayed. `strict` reports the physical verdict. For a full episode replace `hold` with `my_policy:make`, add `--plugins PATH` for a trusted module and omit `--frames`. The factory gets a policy interface with the selected cameras, command limits, timing and task. Return a callable, a policy object with `act`, or a policy and a skills dictionary. See [an agent with action chunks](../examples/hold_policy.py).

## One placement, two starts

```bash
bash milli test 1 runs/home --seed 42 --agent hold --frames 1 --observation proprio
bash milli test 1 runs/ready --seed 42 --posture ready --agent hold --frames 1 --observation proprio
```

- `test N` samples a placement at episode reset. Omit `--seed` for a new unsigned 32-bit seed. Use the same seed, version, task and robot for a paired comparison. Do not assume identical coordinates across robots or builds.
- The 31 feed objectives start with the part in its stock fixture. The default `home` uses a constant waiting posture on each arm. The agent must locate, approach and grasp the part. `ready` starts near the supply fixture with the part still free. For multiple candidate slots it may start above the tray, preserving the need to identify the requested item.
- For M3 undo and return (06 and 07), `handoff` is mandatory and selected automatically. One of four recorded contact states is loaded by seed. The threaded fixture and grasp are preserved. Only the empty return pockets move. They are not new threaded contact states.
- `run base/01-ac-n00` selects the registered fixture and seed. Score these cases separately from random layouts. Distinguish home, ready and handoff starts.

## Python

```python
from milli_sim import environment

def evaluate(policy, seed=None):
    with environment(task_id="rj45", robot="ac", observation="rgb_proprio",
                     command="joint", hz=20) as (task, env):
        obs, _ = env.reset(seed=seed)
        while True:
            action = policy(obs)
            obs, reward, done, timeout, _ = env.step(action)
            if done or timeout:
                return env.report(), env.manifest
```

Call `reset()` again for a new draw. To replay a layout call `reset(seed=n)`. Read camera names and action bounds after reset. The active arm may change between draws. A parked wrist remains visible on a dual-arm robot. The evaluator can use `env.prepare(seed)` to bind the interface first. This caches the first observation until reset. Querying spaces before reset also prepares a draw. Use one environment per worker process because native assets are loaded relative to the engine directory.

## Controls and observations

Registered `run` and random `test` default to `--views mounted`. AC-One exposes `head`, `left_wrist` and `right_wrist`. PiPER, L5 and Panda expose `head` and `wrist`. All images use a 4∶3 aspect ratio. Explicit `--views active` limits AC-One to the head and active wrist for single-arm tasks. A two-arm task keeps all three. Report reduced-view runs separately.

Use `--hand left` or `--hand right` for a side-specific AC-One policy. This binds the same draw as automatic selection first. If no approach exists for that side, record the seed and proposal reported by the error. Do not redraw a replacement. Use `env.interface().mounted_sides` for installed arms and `active_sides` for the action and observation order. `control_hand` records the selected route. Call `env.forward(q, side)` with the joint angles for one active chain to obtain the TCP position and rotation matrix in its fixed base frame.

The default is `rgb_proprio` with 320-pixel image width, 20 Hz commands and one image set per control tick. `rgb` excludes joint readings. `proprio` omits images. `state` includes privileged geometry and must be reported separately. A policy sees the task instruction, time and its authorized sensors. Do not send `layout.json`, the seed or the environment object to a policy. In-process Python plugins are trusted code. A replay cannot establish sensor isolation.

| Mode | Per-arm vector, ending with an absolute jaw opening in metres |
| --- | --- |
| `joint` | Absolute joint targets in radians, then opening |
| `pose_base` | TCP position in metres, unit quaternion in x, y, z, w order, then opening |
| `delta_base` | Base-frame translation in metres and rotation vector in radians, then opening |
| `delta_tool` | Tool-frame translation in metres and rotation vector in radians, then opening |

Deltas are relative to the previous commanded pose. Each AC-One block has 7, 8, 7 or 7 values respectively. Dual-arm policies concatenate the left block then the right. Panda has seven arm joints and receives eight values in `joint` mode. Inspect `env.action_space` for limits. The servo interpolates position targets and solves inverse kinematics for Cartesian commands. There is no public torque mode or automatic insertion, release or retreat. Supported command frequencies are 5, 10, 20, 25, 40, 50, 100, 200, 400, 500 and 1000 Hz. A policy can return a chunk of up to 12 commands by default via the harness. Direct `step` accepts one command.

## What changes

AC-One supports all 33 tasks. PiPER, L5 and Panda also support tasks 01, 02, 03 and 09. The current sampler is `milli-layouts-a1`.

| Cells | Changes on reset |
| --- | --- |
| RJ45, USB-C, USB-A | Port position and approach angle, feeder displacement, cable path and feasible grasp |
| M3 | Workpiece, feeder and key rack positions, subject to the handoff restrictions |
| ICSP | Independent position and yaw of the pin magazine and board |
| FFC, M.2 and DIN relay | Pallet and supply positions, approach orientation, relay bay and matching tool side |
| Terminal, bearing and seal | Source fixtures, target socket, bearing and ring stocks, feeder offsets. Task 20 preserves a 0.7 mm local eccentricity |
| Optics and harness | Optical component locations, wire supports, guide row and guide spacing |
| Slides and inspection | Tray and stage transforms, slide pitch and serial assignment, gauge stock position |

Before the first exposure, the evaluator checks geometric and joint constraints and both feed postures. Kinematic probes never run as episode actions. The limits are task-specific. Projection checks bound the work area in the fixed head image and do not guarantee visibility through occluders, a collision-free approach from home or a successful assembly. The sampler tries at most 32 placements. It raises `NoLayout` after exhausting them. It never replaces a failed rollout or falls back to the frozen cases. Log invalid starts and missing episodes separately.

`layout.json` records the seed, sampler version, accepted proposal (zero-based), rejection counts and world coordinates in mm. `episode.npz` holds actions, rewards, observation digests and the report. `--record` adds HDF5 sensor data. Audit regenerates the placement and compares each observation, reward, stopping point and final mechanical report in the same build. Keep the commit ID and the realized seed list with your results. The sampler uses continuous proposals followed by feasibility checks, so the accepted layouts are not spatially uniform.

```bash
bash milli python tools/check_layouts.py --seed 42 --paired
```

This command checks reset, the first public action and scoring across 45 task–robot pairs, including 43 paired feed starts and two archived handoffs. It does not estimate task success.
