# MILLI × XPolicyLab policy selection

[中文说明](../../docs/xpolicylab.zh-CN.md) · [English examples](../../docs/xpolicylab.md)

## 通用入口

在 MILLI 目录执行 `bash milli xpl setup` 和 `bash milli xpl setup --check`。策略可用上游的 `eval.sh` 直接启动 MILLI，或在本仓库通过 `bash milli xpl` 准备数据和管理进程。参见[原生任务和批量评测](../../docs/xpl-tasks.md)、[动作转换](../../docs/xpl-actions.md)与[模型兼容性](../../docs/xpl-compatibility.md)。

```bash
bash milli xpl list
bash milli xpl inspect --policy_name Pi_05 --ckpt_name lens40
bash milli xpl train --policy_name Pi_05 --ckpt_name lens40 --dry-run
bash milli xpl eval --policy_name DP --task_name lens --ckpt_name lens40 --seed 1 --width 320
```

| 命令 | 行为 |
| --- | --- |
| `list` 与 `inspect` | 查策略名称、源码、解释器、脚本适用条件、配置和证据。`can_pass_standard_args` 表示可分派参数，实际训练还要满足数据、设备、依赖与底模要求 |
| `export` | 导出 AC-One 的 Everyday 双臂示教或 M3 右臂 04、05、08 示教。支持绝对关节与末端动作。默认取前 40 条，按数据量设置 `--count`，至少保留一条用于留出测试 |
| `prepare` | 从 `data/MILLI/<ckpt_name>/<env_cfg_type>/data` 读取标准 HDF5，调用对应转换脚本。ACT、DP 和 TinyVLA 对已有输出复核后再用 |
| `convert` | 组合 `export` 和 `prepare`。同一数据集可换模型，不需复制原始视频 |
| `lerobot` | 在标准 HDF5 导出后先运行 `--lerobot_version v2.1`，再运行 `--lerobot_version v3.0`。每个版本独立环境，完整检查清单、划分和已有导出凭据 |
| `train` | AC-One 双臂关节模式下，ACT、DP 默认使用 MILLI 固定划分和官方模型。SmolVLA 使用本地 LeRobot 命令和 `MILLI_SMOLVLA_BASE`，关闭上传。其他策略按其脚本或配置文件执行 |
| `serve` 与 `eval` | 单独启动本机服务或在同一节点自动启动、运行并清理服务。评测生成 `plan.json`、`provenance.json`、`server.log` 与经核验的 `eval/report.html` |
| `pipeline` | 依次调用转换、训练、评测。新训练请改用新的运行名或 seed。仅评测已有权重时选择 `eval` |

```bash
bash milli xpl export --ckpt_name new-lens --source "$EVERYDAY" --count 40
bash milli xpl lerobot --ckpt_name new-lens --lerobot_version v2.1
bash milli xpl lerobot --ckpt_name new-lens --lerobot_version v3.0
bash milli xpl pipeline --policy_name DP --ckpt_name new-lens --epochs 4 --batch_size 16 --width 320
```

`--seed` 区分训练运行。默认按清单前 N 个留出种子评测，N 由 `--episodes` 设置。没有清单时从 `--seed` 开始取连续布局，不能据此声称留出测试。`--plan` 自定义计划自行负责数据隔离。`--frames` 仅用于短测。单臂、双臂和 `joint`、`ee` 的支持取决于对应任务与模型。原始示教转换器只承诺 AC-One 双臂绝对关节标签，不会把关节目标冒充末端位姿或增量指令。统一评测拒绝越界输出。

## 训练和验证划分

对 AC-One 双臂绝对关节示教，ACT、DP 和下表中的训练数据准备流程以清单顺序取前 80% 训练。40 条时取前 32 条，保留 8 条验证，另有 10 条留出。命令 `lerobot` 单独导出完整 40 条，供转换检查和自定义流程使用。其他策略需要按各自训练脚本核对验证集，不能默认它们有同样的划分。

| 自动准备的训练集 | 策略 |
| --- | --- |
| LeRobot v2.1 | AHA_WAM、Abot_M0、Being_H05、GR00T_N17、LingBot_VA、LingBot_VLA、RISE |
| LeRobot v3.0 | DreamZero、GalaxeaVLA、InternVLA_A1、SmolVLA |

`prepare` 和 `pipeline` 自动在工作区 `data/lerobot-train-v21` 和 `data/lerobot-train-v30` 下生成或核对训练数据，使用两套 LeRobot 解释器。可通过 `MILLI_LEROBOT_PYTHON` 和 `MILLI_LEROBOT3_PYTHON` 指定。单独执行 `train` 前需先运行 `prepare`。私有训练命令或 `--upstream` 不进行自动数据分派。

- Abot_M0 与 GR00T_N17 单独保存元数据，链接训练集视频和向量。GR00T 使用上游统计代码验证双臂 16 步相对动作。LingBot_VLA 根据训练集计算关节与夹爪统计，评测读取训练输出的配置与最新数字步数的 hf_ckpt。
- DreamZero 训练选择 14 维双臂原生布局，明确指定数据目录。外部权重需核对原生布局、采样率和配置。GalaxeaVLA 使用 v3.0 任务文本和单独的统计缓存。
- Being_H05、RISE、LingBot_VA 另需在策略环境中执行各自的转换。核对数据来源不代表完成了潜变量或文本嵌入计算。其他策略也仍需相应的模型环境和预训练资源。

## 安装与策略环境

按[接入步骤](../../docs/xpolicylab.zh-CN.md)注册相邻仓库。常用命令有 `tasks`、`plan`、`results`。选择原生入口时，在已激活的策略环境内运行该策略自带的 `process_data.sh`、`train.sh` 或 `eval.sh`。数据转换和训练参数以模型自己的文档为准。

模型解释器可用 `--python` 或 `MILLI_XPL_<大写策略名>_PYTHON` 设置，连字符改为下划线。自动搜索策略目录的 `.venv` 和工作区 `<小写策略名>-env/.venv`。外部权重用 `--checkpoint` 传入目录或文件，部署配置用 `--deploy`，模型字段用 `--set key=value`。官方批量模式使用一个环境槽，支持 `--eval_batch true`、`--stream`，特殊部署循环用 `--deploy_loop`。只运行可信本地策略脚本。API 模型需要独立凭据，可能向外部服务传输观测。

特殊命令用 `--profiles <JSON文件>` 或工作区的 `milli-policies.json`。每个策略的 `train`、`prepare`、`server` 均为完整 argv 数组，按需要提供，按策略目录执行，不经 shell 拼接。路径相对工作区。可用 `{python}`、`{policy}`、`{raw}`、`{lerobot}`、`{lerobot3}`、`{run}`、`{seed}`、`{gpu_id}` 和标准命名参数。服务模板另有 `{host}`、`{port}`、`{checkpoint}`、`{deploy}`、`{protocol}`。示例配置仅演示解释器和底模路径，需换成本机实际路径。

```json
{
  "SmolVLA": {
    "python": "envs/SmolVLA/bin/python",
    "env": {
      "MILLI_SMOLVLA_BASE": "{workspace}/weights/smolvla_base",
      "MILLI_SMOLVLA_STEPS": "10000"
    }
  }
}
```

## English quick reference

From MILLI, run `bash milli xpl list`, then `inspect` with the exact adapter name. Use `--dry-run` to preview command arguments. Export the source split once, prepare the native input format for each model, then train and evaluate. `pipeline` combines these steps for compatible adapters. `--profiles` accepts per-policy JSON with an interpreter, environment, custom prepare/train/server argv and deployment overrides. Point the launcher to compatible local weights. Native scripts that only support another platform or require proprietary training code are listed in the report. The catalog checks source files and signatures, without running any model. A valid rollout may still fail the task.

## Runtime

- MILLI uses its own environment with the XPolicyLab client, h5py and PyAV. The converter reads AC-One Everyday files with three RGB views at 30 Hz, 50 Hz joint state and absolute targets.
- The GPU worker uses a separate Python 3.10 interpreter for XPolicyLab. The tested stack includes PyTorch 2.8.0+cu128, torchvision 0.23.0, IPython 8.39.0, h5py 3.16.0, and the dependencies of XPolicyLab's pyproject.toml. Pre-cache torchvision's ResNet-18 ImageNet weights for offline nodes. The client and worker must agree on the XPolicyLab revision.
- Set `ACT_PYTHON` to the worker interpreter. The launcher adds the parent workspace, the checkout and `policy/ACT/detr` to the model import path. Use a GPU allocation that exposes the assigned device as CUDA device 0.
- `data/MILLI/<name>/milli_dual6/validation.json` binds the converted manifest to the checked ACT data directory. The upstream converter writes `policy/ACT/TASK_CONFIGS.json`. Run conversions sequentially within a checkout. Use fresh dataset names to keep existing runs reproducible.

## Scope

`bash milli xpl` drives the official ACT preprocessor, policy class and server. Its training loop and evaluation launcher live in MILLI. The integrated example uses absolute 14-D dual-arm joint commands with gripper gaps in metres. The general WebSocket client also supports other robot dimensions. A validated client interface alone does not imply compatible model weights.
