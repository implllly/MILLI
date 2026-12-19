# 在 XPolicyLab 上发现和批量评测 MILLI 任务

先按[接入说明](xpolicylab.zh-CN.md)安装 MILLI 和 XPolicyLab。下列命令从 MILLI 目录运行。

## 发现任务

```bash
bash milli xpl tasks
bash milli xpl tasks --domain industrial --env_cfg_type milli_single6
bash milli xpl tasks --tasks 4,life/lens,ffc
```

任务表来自 MILLI 原生评分注册表、工业工位和生活场景。当前有 33 个工业任务、30 个生活任务，合计 435 种任务和机器人组合。每条记录含中英文名称、原生 ID、评分维度、时间上限和机器人对应的 `env_cfg_type`。查看 `compatible_robots` 可确认当前模型能控制哪些机器人。目录中的兼容性表示控制接口匹配。MILLI 源码包含 13 款机器人资产，策略权重和训练数据需另备。

| `env_cfg_type` | 工业任务 | 生活任务 | 默认机器人 |
| --- | ---: | ---: | --- |
| `milli_single6` | 9 | 30 | 工业 AC-One 单臂，生活 PiPER |
| `milli_single7` | 4 | 30 | Panda |
| `milli_dual6` | 24 | 30 | AC-One 双臂 |
| `milli_dual7` | 0 | 30 | [天机 Marvin Pro](everyday.zh-CN.md#机器人与相机) |

`--tasks all` 选择当前配置兼容的所有任务，每项取一个机器人。`--arm` 可固定机器人，`--domain industrial` 或 `--domain everyday` 可缩小范围。指定任务列表时若有任一任务与配置不兼容，计划会报错。要在 AC-One 上覆盖全部 63 项，分别用单臂和双臂配置生成计划。

```bash
bash milli xpl plan --tasks all --env_cfg_type milli_single6 --arm ac --out runs/ac-single.json
bash milli xpl plan --tasks all --env_cfg_type milli_dual6 --arm ac --out runs/ac-dual.json
```

工业 AC-One 的三路相机不决定控制臂数。单臂模式保留实际相机名称，同时用 `cam_wrist` 引用活动侧的腕部图像。工业 M3 只使用右臂，原生任务 6 和 7 从交接姿态开始。其他单臂任务可保留 `--hand auto` 让模拟器根据场景选择手。

## 生成和执行计划

下面用示例策略做一次四回合接口检查。两个任务分别使用布局种子 20 和 21，每回合最多两帧。

```bash
bash milli xpl plan --policy_name demo_policy --tasks lens,ffc --seeds 20,21 \
  --frames 2 --observation proprio --out runs/check-plan.json
bash milli xpl eval --policy_name demo_policy --ckpt_name demo \
  --plan runs/check-plan.json --out runs/check-suite
bash milli xpl results --out runs/check-suite
```

也可把 `--tasks` 和 `--seeds` 直接传给 `eval`。省略 `--frames` 即按任务的完整时限评测。输出计划文件和评测目录需要使用新路径。

- `--task_name` 选单项，默认 `lens`。`--tasks` 接受逗号分隔的任务名、工业编号或生活任务键，例如 `rj45,4`、`life/lens,ffc`。
- `--seeds` 指定每项共用的布局种子。没有切分清单时，可用 `--seed 20 --episodes 2` 依次选择 20、21。模型的运行种子由 `--seed` 指定。
- 若 `--ckpt_name` 对应的 MILLI 数据目录存在 `manifest.json`，或显式指定了 `--manifest`，则只允许清单对应任务及其留出种子。默认按 `held_out` 顺序取前 `--episodes` 项。传入 `--plan` 时按自定义计划执行，不宣称使用训练时的留出集。
- 每个回合创建独立 MILLI 工作进程，模型服务在整批评测中保持运行，按回合重置。多任务策略须能从每回合的 `instruction` 选择行为。若模型启动时按 `task_name` 绑定网络或权重，请逐任务启动。
- 批量计划按顺序运行。`--eval_batch true` 使用 XPolicyLab 的批量 RPC，每次提交一个环境、`env_idx=0`。默认从部署配置读取该选项。逐回合模式与批量 RPC 都使用原生 MILLI 评分。

## 复用 XPolicyLab 的评测入口

官方 `eval.sh` 通过工作区的 `scripts/eval_policy.sh` 启动 MILLI。最后两个参数分别是策略 Conda 环境与上游评测 Conda 环境。评测环境需安装 PyYAML，可以与策略环境相同，名称不限。MILLI 仿真进程使用自己的解释器。示例策略仅用于模拟器接口检查。

```bash
EVAL_ENV=${EVAL_ENV:-"$POLICY_ENV"}
MILLI_XPL_TASKS=lens,ffc MILLI_XPL_SEEDS=20,21 MILLI_XPL_FRAMES=2 \
MILLI_XPL_OBSERVATION=proprio MILLI_XPL_OUT="$PWD/runs/native-check" \
bash ../XPolicyLab/policy/demo_policy/eval.sh MILLI lens demo milli_dual6 joint 0 0 0 "$POLICY_ENV" "$EVAL_ENV"
```

客户端会尝试从普通数据集名自动发现留出清单。完整运行名如 `MILLI-lens40-milli_dual6-joint-0` 的基准、机器人、动作和运行种子都匹配时，客户端会查找 `lens40` 的清单。若传入绝对路径、含斜杠的相对路径或权重文件名，客户端只记录末尾名称。请用 `MILLI_XPL_MANIFEST` 显式指定留出清单。

也可通过 `MILLI_XPL_PLAN` 指定已有计划，或用 `MILLI_XPL_MANIFEST` 和 `MILLI_XPL_EPISODES` 选择留出样本。已有计划自带任务与种子，不能同时指定这两类选项。外部服务的检查点名称仅为声明，`checkpoint_verified` 保持为 `false`。

## 阅读结果

- `summary.json` 给出任务数、计划与已计分回合数、通过与失败数、缺失数、原生校验结果和分组统计。所有率均为 0 到 1 之间的小数。组内先按任务计算严格通过率，再对任务等权平均。
- `success_rate` 只在完整时限、评分证据齐全且所有回合属于同一可比组时给出。短测使用 `diagnostic_rate`。跨机器人、协议或预算混合时，查阅 `groups` 下的 `by_task`、`by_domain` 及各组 `strict_rate`。原生排除的故障负例和演示记录列在 `excluded`，不计入 `passed` 与 `failed`。`strict_counts` 保留所有回合的原生判定分布。缺失和无效证据单列，未定义的率为 `null`。
- `episodes.csv` 每行对应一个计划回合，包含布局种子、评分状态、结束原因、控制频率、视频和原始记录的相对路径。原生 `eval/evaluation.json` 提供每项检查和评分细节，`eval/report.html` 可离线阅读。未完成的批次可能尚未生成详细报告。
- `bash milli xpl results --out runs/check-suite` 会从原生记录重新校验并返回摘要。也可指向 `runs/check-suite/eval`。原生证据放在 `eval/`，上层 XPolicyLab 文件不会改变原生索引。

运行 `bash milli python tools/check_xpl_tasks.py` 可检查任务注册、启动参数、留出隔离和缺失证据处理。运行 `bash milli python tools/check_xpl_client.py` 可检查本机 WebSocket 的逐步和批量调用。
