# 批量数据采集

[English](collection.md) · [随机布局](random-layouts.zh-CN.md) · [机器人接口](robot-interface.zh-CN.md)

`milli collect` 按 **task → case → episode** 组织可恢复的随机布局数据集。一个 case 是“一个任务 + 一个已注册机器人”。每个 episode 的 uint32 seed 在 `collect plan` 阶段一次分配并冻结，并在整个数据集内唯一。采集只保存公开观测流、动作、奖励、判决和原生报告，不自动过滤成功样本，也不附带训练格式导出。

## 快速开始

在安装好的源码根目录运行：

```bash
bash milli collect plan --config examples/collect.json --dataset runs/collect-demo
bash milli collect run --dataset runs/collect-demo --workers 2
bash milli collect verify runs/collect-demo
```

PowerShell：

```powershell
.\milli.cmd collect plan --config examples\collect.json --dataset runs\collect-demo
.\milli.cmd collect run --dataset runs\collect-demo --workers 2
.\milli.cmd collect verify runs\collect-demo
```

示例配置使用短 `horizon` 和 `hold` 诊断策略，方便快速跑通，不代表训练好的策略。正式采集时删除 `defaults.horizon`，让 episode 使用任务完整预算。把 `policy.agent` 换成你的 `module:factory`，并把 `policy.plugins` 指向可信插件目录。工厂接口与评测一致：接收 `env.interface()`，返回可调用对象、带 `act` 的对象，或 `(policy, skills)`。

## 配置与 seed 分配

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

- `task` 可用规范完整 ID（`industrial.rj45.port5/v1`、`life/lens`），也可用统一目录短名（`rj45`、`lens`）。冻结计划中会同时记录二者。
- 每个任务包含一个或多个 `cases`；每个 case 指定已注册的 `robot` 和回合数。同一 task+robot 可以重复出现，但协议/选项必须完全相同；不兼容配置在 plan 阶段直接拒绝。
- `seeds` 显式给出种子；`seed_start` 连续分配；两者都不给时，`collect plan` 只抽取一次唯一种子并写入 `collection.json`。种子在任务、机器人之间也全局唯一。
- 协议默认值可在任务级 `options` 和 case 级 `options` 覆盖。支持字段为 `observation`、`action`、`hz`、`horizon`、`width`、`samples`、`stride`、`chunk`、`language`、`views`、`hand`、`posture`、`render_threads`、`on_demand`。省略 `horizon` 表示完整任务预算；episode 元数据中的 `resolution` 由 `width` 推导。
- 任务与机器人相关的约束（例如允许的 `hand` 和 `posture`）会在 plan 阶段拒绝不兼容组合。每个 case 还冻结当前机器人模型与资产的 `robot_sha256`，模型改动后旧计划无法通过校验。
- `policy.checkpoint` 和 `policy.checkpoint_sha256` 作为元数据冻结。每个 worker 还会计算策略工厂源码的 `driver_sha256`。

## 命令与恢复语义

```bash
bash milli collect plan --config CONFIG --dataset DATASET
bash milli collect run --dataset DATASET --workers 4
bash milli collect run --dataset DATASET --resume --workers 4
bash milli collect run --dataset DATASET --resume --retry-failed --workers 4
bash milli collect verify DATASET
bash milli collect verify DATASET --allow-incomplete
```

- `plan` 要求输出目录尚不存在，原子创建 `collection.json` 和初始派生索引。`collection.json` 是不可变计划。
- `run` 最多同时启动 `--workers` 个独立子进程，每个进程只运行一个 episode。MILLI 原生会话会切换工作目录，因此环境不能靠线程共享进程。
- worker 先写入 `cases/<robot>/episodes/.staging/`，直接校验自包含的 `observations.h5` 录制，最后写 `episode.json`，再把暂存目录原子改名为 `000000`、`000001` 等正式目录。
- 如果数据集已经有 episode 或暂存内容，普通 `run` 会拒绝继续。必须传 `--resume`：先校验已有完成记录并跳过，修复残留 `.staging` 为 `interrupted`，重建派生索引，再运行 pending 项。
- `--retry-failed` 必须配合 `--resume`，只重跑 `error` 和 `interrupted`，并严格复用原冻结 seed。`no_layout` 对同一种子是确定性的，因此保留而不重试。旧回合会保留到新尝试完成归档并原子发布（`completed` 替换需先通过录制校验）；worker 参数错误、启动失败或替换失败不会删除旧记录。替换过程被中断留下的残留暂存或备份会在下一次 `--resume` 时回收，最后一次已发布的尝试始终为准。
- `--fail-fast` 在遇到第一个非 completed 结果后不再启动新回合，并终止仍在运行的 worker，把它们的暂存记为 `interrupted`。中止时 CLI 返回非零退出码。
- 数据集锁阻止两个写进程同时修改同一数据集。

状态含义：

| 状态 | 含义 |
| --- | --- |
| `completed` | 回合运行到终止或配置预算，录制通过自包含 `observations.h5` 校验；任务判决仍可能是严格成功或失败。 |
| `no_layout` | `env.prepare(seed)` 抛出 `NoLayout`。种子保留，可单独诊断。 |
| `error` | worker 捕获到策略、环境或 I/O 异常，`error.json` 记录类型、阶段、消息和堆栈。 |
| `interrupted` | worker 在发布前退出，或恢复进程发现残留暂存。保留种子与已有部分证据。 |

## 目录组织

```text
DATASET/
├── collection.json                  # 冻结计划
├── dataset.json                     # 派生总清单
└── tasks/
    └── <task-slug>/
        ├── task.json
        └── cases/
            └── <robot>/
                ├── case.json
                ├── index.json         # 派生索引，可重建
                └── episodes/
                    ├── 000000/
                    │   ├── episode.json       # 回合身份、状态、判决与产物摘要
                    │   └── observations.h5    # 自包含录制：观测、动作、奖励、图像与元数据
                    └── 000001/
```

任务目录名由可读、跨平台可移植的名称加规范任务 ID 的短摘要组成，避免大小写折叠或改名碰撞；case 目录直接用注册机器人 ID；episode 目录使用 case 内六位序号，seed 始终从计划、索引和元数据读取，不依赖目录名。

`collection.json` 保存策略元数据、接口/目录版本、task/case 定义、机器人模型摘要和冻结种子。`dataset.json`、`task.json`、`case.json`、`index.json` 都是派生文件，`run --resume` 会从计划和 episode 元数据重建；`case.json` 记录该 case 的 `robot_sha256`。`collect verify` 会拒绝不支持的额外文件。

成功回合只包含 `episode.json` 和 `observations.h5`。失败回合包含 `episode.json` 和 `error.json`；如果失败发生在录制文件落盘之后，已完成的 `observations.h5` 也会作为证据保留。采集流程不再生成 `episode.npz`、`launch.json`、`layout.json`、`interface.json`、`report.json`、`result.json` 等伴生文件；`milli test --record` 主流程的产物保持不变。

### `episode.json`

每个正式 episode 使用统一字段：

- `format`、`collection_sha256`、`task_id`、`catalog_id`、`domain`、`task_catalog_version`、`interface_version`
- `robot`、`case_id`、`case_sha256`、`episode_index`、`directory`、`seed`
- `status`、`error`、`strict`、`fault`、`steps`
- `protocol`：冻结的 observation、action、频率、stride、宽度、samples、chunk、语言、views、hand、posture、渲染线程与按需渲染设置
- `effective`：运行时解析后的 posture、控制手、活动/安装臂侧、相机、起点、动作维度、分辨率、观测/图像频率与实际 horizon
- `policy`：工厂、标签、插件、checkpoint 元数据和工厂源码摘要
- `counts`：steps、observations、actions、image sets、相机数量
- `artifacts`：除 `episode.json` 外目录中每个文件的路径、SHA-256 和字节数（正常 completed 时仅有 `observations.h5`）

`observations.h5` 是唯一的录制数据文件，包含回放与复核所需的全部信息：`data/actions`、`data/rewards`、按步对齐的 `data/observations`、相机图像 `data/images`、图像来源时刻 `data/image_tick` 与步索引 `data/image_index`、`data/terminated`、`data/truncated`、`data/query_tick`；`meta/interface` 固化动作接口，`meta/launch` 保存启动与策略元数据，`meta/events` 记录策略查询与相机回执，`audit/report` 保存原生报告（含实际摆位 `random_layout` 与协议），`audit/observation_digests` 保存观测链摘要，`audit.attrs.strict` 保存严格判决。文件顶层的 `format` 与 `complete` 标识录制格式和完整性。失败回合另有 `error.json`；半成品 `.partial` 不会发布。

## 验证

`collect verify` 会检查：

- 计划 schema、规范任务/机器人注册、接口/目录版本以及可移植且防碰撞的路径；
- 精确目录布局以及所有 task/case/index/dataset 派生元数据；
- 全局 seed 唯一、episode 序号连续、同一 case 内冻结协议兼容；
- 每个 artifact 的大小/SHA-256 以及 episode 身份字段；
- 直接校验所有 completed 的 `observations.h5`，包括格式与完整性、动作/奖励/观测有限值、动作/奖励/观测/图像对齐、seed 与协议一致性、interface/launch/report 元数据、策略查询与相机回执、逐帧观测摘要链和像素回读，不依赖任何伴生 JSON 或 NPZ；
- `NoLayout`、error、interruption 的元数据、保留种子及现有证据。

`verify --allow-incomplete` 允许尚未运行的 pending 回合。结构完整的已结束数据集可以包含 `no_layout`、`error`、`interrupted`；训练前请检查 `counts` 和每个 `episode.json`，不要把 `complete` 误当成全部成功；`all_completed` 会单独报告。
