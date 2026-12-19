# 评测与视频导出

[English](evaluation.md) · [随机布局](random-layouts.zh-CN.md) · [示例计划](../examples/eval.json)

从当前源码运行。升级后重新执行 `bash install.sh`，安装视频依赖 PyAV。Windows 用 `.\install.cmd` 安装，下文的 `bash milli` 换成 `.\milli.cmd`。每次评测使用新目录。

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

直接打开 **`runs/check/report.html`**。示例在三个工位各保持原姿态四个控制步，仅 RJ45 请求 RGB。这是接口短测，不能用于正式排名。

报告默认英文。右上角可切换简体中文、日语、韩语、法语、德语或西班牙语。判据和公式说明提供中英两版，其他语言下显示英文。字体和译文均可离线使用。

```text
runs/check/
  report.html        离线播放器与回合列表
  evaluation.json    v2 五维成绩、逐项通过条件、实测值与失败原因
  summary.json       覆盖率、失败数和严格成功率
  episodes.csv       每个计划回合一行，含相对路径
  videos/
    global/rj45/seed-1000.mp4
    inputs/rj45/seed-1000/head.mp4
    inputs/rj45/seed-1000/left_wrist.mp4
  records/
    plan.json        固定本轮工位、种子和视频设置
    manifest.json    回合、状态和文件摘要
    raw/default/rj45-seed-1000/    原始观测、物理状态和判决
    traces/rj45/seed-1000/         时间轴、视频校验信息和终态图 terminal.png
```

请完整保留目录。只分享播放效果时，可复制 `report.html` 和它旁边的 `videos/`。要使用页面上的评测明细链接，还需复制 `evaluation.json`。`records/` 和明细中包含仿真真值，请与被测策略隔离。只加载可信的计划、插件、录像与编译模型。

## 读懂 evaluation.json

用 `--out` 指定输出目录。Protocol v2 的 `milli eval` 在处理完计划后自动写入该目录的 `evaluation.json`，同时在终端输出 `evaluation` 路径。打开离线报告也可以点击“评测明细 JSON”。文件覆盖本轮计划中的任务，包含执行中断的回合。评测过程中可先看 `summary.json`。

| 要看什么 | JSON 中的位置 |
|---|---|
| 版本和覆盖范围 | `schema_version` 为 `milli.evaluation/2`，`protocol` 为 `milli-63-v2`，过程评分版本为 `milli.points/1`。`summary` 中的 `tasks`、`planned`、`scored` 分别为任务数、计划回合数、严格判定已有结果的回合数 |
| [三级百分制](protocol-v2.zh-CN.md#三级百分制) | 在 `summary.scorecard.groups[]` 查看 `milli_score`、`dimension_scores`、`strict_rate`、`coverage` 和 `by_task[任务名].task_score`。回合中有 `episode_score`，逐项判据有 `points` 和 `formula` |
| 通过率 | `summary.groups[].overall.rate` 是任务等权严格成功率，`dimensions` 为五维通过率，`gates` 为验收条件。这里的 `milli_score` 保留历史五维通过率均分 |
| 回合 | 在 `episodes` 中查找回合 ID，如 `rj45/seed-1000`。查看 `strict`、`dimensions`、`gates` 和 `outcome_reason`。`failure_reasons` 只汇总判为失败的判据 |
| 判据 | 例如 `episodes["rj45/seed-1000"].checks.pins`。`group` 是归属，`requirement` 是通过阈值或事件条件，`unit` 和 `window` 标明单位与测量时段。`actual` 按原始字段名给出读数，`status` 和 `reason` 说明结果，`blocked_by` 列出未满足的前置判据 |

例如 RJ45 的 `pins` 属于 `insertion`，要求 8 路触点各大于 0.01 N 且错接不超过 0.01 N。若进入触点检测且 `actual["detail.pin_min"]` 为 0，最小接触力未达标。若尚未达到检测深度，查看 `blocked_by` 中的 `audit_depth`。

`measurements` 保留补充的原始字段。仿真提前停止时，部分字段可能仍是初始化值。请以各判据的 `status` 和 `actual` 为准。原始记录仅提供事件结果时保留布尔值，未记录的数值不作推算。`actual: null` 表示没有可列出的实测字段。生活任务将运行时故障与示例中刻意引入的错误分开记录。

遇到 `NOT_REACHED` 时，即使存在部分读数也不能当成该阶段已执行。`N/A` 表示不适用，`UNKNOWN` 表示证据不足，`INVALID` 表示无效。短测分数标为诊断。相同设置仅图像采样间隔不同时，`summary.scorecard.mixed_preview` 另列非正式汇总，分组成绩保持独立。选择成绩单中的柱条可查看判据、实测值和同步回放。

在当前版本生成的评测目录中，用 `bash milli export --resume runs/check --only report` 重建报告。该操作会更新报告文件并复核视频，无需重跑策略。建议在副本上操作。用 `bash milli verify-export runs/check` 核对原始记录和明细。

### 接触、复测与连续保持

| 项目 | 严格验收窗口 |
|---|---|
| 01 · RJ45 | 插深在 [0, 11.65) mm 时双指各 >0.01 N。只允许单指短时降力，单次 ≤0.025 ms、累计 ≤0.25 ms。前后相邻步必须都在窗口内且双指夹持，跨这几步插深不得回退。8 路触点、锁舌和 2→5 N 回拉仍分别验收。 |
| 13、14 · 弹簧端子 | 从抬升到插深首次超过 4 mm，四面中只许一面降至 ≤0.13 N，单次 ≤0.60 ms、累计 ≤1.20 ms，前后须恢复。跨界的中断整段以及此后的每次中断均须 <0.41 ms。跨界之前的部分仍计入搬运预算。拆线重抓至归架仍要求连续夹持。 |
| 15、17 · 轴承与挡圈 | 松手后先保持三点独立支承 105 ms。此后至挡圈工具撤离，允许一个支点降至 ≤0.075 N，单次 ≤0.10 ms、累计 ≤0.20 ms，前后须恢复。受力平衡、姿态、工具避让和末段独立承重仍须达标。 |
| 30 · 双销检具 | 只接受 012、0012、0112 或 0122。抬升 >4.5 mm 才分次。含复测在内，每次都须满足定位和连续 80 ms 稳定要求，全程峰值 <0.665 N。 |
| E13–E16 · 钥匙开柜或开箱 | 有效转锁后开角连续 ≥40° 满 0.30 s，跌破即重新计时。允许扶住或抽出钥匙。有物品版本还要求每件物品全程至少部分留在内腔，且不接触外部桌面。 |
| E17 · 耳套扣合与悬提 | 双指夹住耳机，耳套扣合、抬高 >6 mm 且不接触耳机以外的物体。以首个合格时刻为零，连续保持 0.24 s，中断后重计。 |

01 用相邻步的夹持恢复和插深变化检查失控，未单独设定横向滑移阈值。26 玻片上片与归还的正式时限仍为 15 s。

新计划使用当前的 `rules_sha256`。旧汇总值无法判定新条件时，相应判据记为 `UNKNOWN`。例如，旧报告的最小夹持力无法说明单次失力持续了多久。要补齐证据，需在相应物理模型中重放轨迹或重新评测。原始成绩保留。

## 63 项任务的统一五维评测

`milli-63-v2` 在同一份计划和成绩单中纳入 33 项工业任务与 30 项生活任务。两者是场景分类。保留原有任务 ID、仿真时限与原生判定作为对照。v2 从逐项测量独立计算严格成功。AC-One 能运行全部 63 项。PiPER、L5 和 Panda 各覆盖 34 项，双臂 PiPER 与天机各覆盖 30 项。共 225 种任务与本体组合。

| 能力 | 适用工业任务 | 适用生活任务 | 合计 |
|---|---:|---:|---:|
| M · 安装 mounting | 23 | 8 | 31 |
| I · 插接 insertion | 19 | 24 | 43 |
| L · 锁紧 locking | 19 | 9 | 28 |
| L · 松脱 loosening | 4 | 9 | 13 |
| I · 检验 inspection | 7 | 2 | 9 |

在当前源码安装后用以下命令检查任务、生成计划和复核判据。首次检查可使用 `--observation proprio` 和 MuJoCo 回放。Windows 将 `bash milli` 替换为 `.\milli.cmd`。

```bash
bash milli score catalog --unified
bash milli score plan unified runs/plan63 --arm ac --episodes 1 --seed 0 --observation proprio
bash milli score verify runs/plan63
bash milli eval --plan runs/plan63 --out runs/eval63 --agent hold_policy:make --plugins examples --video-renderer mujoco
bash milli verify-export runs/eval63
bash milli score report runs/plan63 runs/eval63 runs/scores63 --require-complete
```

保持姿态策略只供接口检查。评测视觉策略时用新目录重建计划，使用 `--observation rgb_proprio`，换成实际策略与插件目录。RGB 计划校验 `MILLI_VISUAL_PROFILE` 和光照种子设置。控制、图像和动作块参数可在 `score plan` 声明。默认 `--views mounted` 提供全部机载相机。`--views active` 对 AC-One 单臂操作仅提供头部和活动腕部视角。单臂本体提供 `head` 和 `wrist`，所有策略图像均为 4∶3。正式统一计划采用完整时限，拒绝 `--frames` 截短记录。默认只选 AC-One，每个任务一个种子，数量是示例配置。比如 `--episodes 10 --seed 100` 将每个任务固定为 100–109 共 10 个种子，AC-One 全集共 630 回合。不同任务或本体上的相同种子不代表同一几何布局。计划的 `robot_sha256` 绑定注册配置、共享模型和控制代码以及本体资产。工业 06、07 沿用原生交接起点，其余从待机位起步。

- 用 `--task 2 --task life/lens` 选择混合子集。可按 `--capability locking` 或 `--domain everyday` 筛选。显式指定不支持的任务与本体组合会报错。使用相同计划和相机输入复测其他策略，再用 `score report ... --compare 第二个评测目录` 对比。保持不同方法使用的输出目录相互独立。
- `plan.json` 绑定判据实现与规则表摘要，`cases.csv` 列出每个回合的适用能力。`rules.csv` 每个任务只列一次判据，含归属、证据字段、阈值、单位、测量时段和前置条件。验收时核对三份文件。
- `episodes.csv` 中的 `strict` 为 v2 判定，`native_strict` 为原生结果。`strict_status`、五维和质量条件使用六种状态。查看 `report.html` 回合详情可展开各项依据。原始 `report.json`、奖励和策略输入保留原生语义。
- 详见 [MILLI Evaluation Protocol v2](protocol-v2.zh-CN.md)。`summary.json` 的 `milli.groups` 按方法、本体和协议分组，`overall.rate` 是任务等权严格成功率，`milli_score` 是五维等权百分制分数。缺陷件、示例和短测不进入正式成绩。用 `score report ... --require-complete` 检查评分完整性，用 `verify-export` 核验视频和证据，用 `audit` 做物理复算。
- 运行 `bash milli score rescore runs/eval63 runs/compare-v2` 在新目录生成 `comparison.csv` 和 `comparison.json`，对同一批测量值分别应用原生判据、v1 和 v2 评分规则。此命令仅复算已有证据。
- 固定 Industrial 的 934 个可运行配置、随机 Industrial 和 Everyday 共用机器人实现，固定测试集单独计分。请用 `milli-2.0.0` 重新生成计划和记录。校验会检查运行器、`milli.robot/1` 接口、本体摘要和评分规则。旧数据应在生成该数据的代码版本中核验。

## 运行策略

完整的 `run`、`test` 和 `life test` 自动导出上述结构。单次 `--frames` 短测及 `life demo` 默认保留原来的轻量输出，加 `--videos` 开启视频。单次运行可用 `--raw-only --record` 生成含 HDF5 的平铺目录。批量 `eval` 总是导出视频。

```bash
bash milli run base/01-ac-n08 runs/left --hand left --agent ac_one:make --plugins examples --observation rgb_proprio --frames 2 --videos
bash milli audit runs/left
bash milli frames runs/left
```

固定测试集可从当前版本生成评测计划。下面的保持姿态策略用于走通全时长评测，实际使用时换成自己的策略工厂。

```bash
bash milli score plan dev runs/plan --task 31 --arm ac --observation proprio
bash milli eval --plan runs/plan --out runs/dev31 --agent hold_policy:make --plugins examples --video-renderer mujoco --video-width 320 --video-fps 5
bash milli score report runs/plan runs/dev31 runs/scores --require-complete
```

自定义评测可仿照 [eval.json](../examples/eval.json)。`cases` 中的单项设置覆盖 `defaults`。`track` 取 `fixed` 时填 `key`，取 `random` 时填 `number`，取 `life` 时填 `task`。后两者可指定 `arm` 与 `seed`，未指定的种子在第一轮开始前确定。同一工况可用不同的 `variant` 标签或正整数 `repeat` 序号区分。标签本身不会切换渲染器。命令行 `--agent`、`--plugins`、`--input-cameras` 优先。顶层可填写自行声明的 `checkpoint` 标识和 `checkpoint_sha256`。

## 机载相机的 CPU 渲染

固定工业 `run`、随机工业 `test` 和生活任务 `life test` 都支持 `--render-threads N`，范围 1～64，默认 1。下例保持采样率和曝光时刻，让每台相机使用 4 个 Cycles 线程。固定和统一计分计划均要求单线程渲染策略图像。多线程适合性能测试和自定义评测。

```bash
bash milli run base/01-ac-n00 runs/cpu4 --agent hold --frames 24 --record --observation rgb_proprio --hz 20 --width 320 --samples 4 --stride 4 --render-threads 4
bash milli audit runs/cpu4
```

自定义计划可在 `defaults` 或单条配置中填写 `"render_threads": 4`。Python 接口使用 `milli_sim.environment(..., render_threads=4)`。检查 `launch.json` 的 `options.render_threads`。独立接入的策略脚本需要向环境传入此参数。回看视频的线程数用 `--video-threads` 单独设置。

在 Linux ARM64 上，启动器在启动 Blender 之前先绑定相机进程并将线程数传给 Blender。默认在进程获准使用的 CPU 中依次检查核心容量、最高频率和 Cortex-X925/A725 标识，优先放在性能核上。性能核不足时继续使用其余可用核。无法区分核心时，各核按进程号轮换。不会解除容器或作业限制，也不改变策略进程和物理仿真的亲和性。

- `MILLI_RENDER_AFFINITY=auto` 默认只在 ARM64 优先性能核。工业任务在 x86 上沿用原有轮换方式。`performance` 在其他 Linux 主机也尝试优先高性能核。`legacy` 恢复按进程号轮换。`inherit` 完全沿用上级 CPU 掩码。
- `MILLI_RENDER_CPUS` 可指定精确的逻辑 CPU 列表，例如 `5-8`。先确认本机拓扑及允许的 CPU。该设置优先于自动选核，不能与 `inherit` 同用。掩码与线程数独立，多进程时宜使用互不重叠的核。

在目标设备上复测，按顺序和逆序各跑一轮。把 `--task 1` 换为 `--task 2` 可测 USB-C。可选 `--cpus` 接受有序且逗号分隔的 CPU 编号，取前 N 个给 N 线程测试，每个物理核建议只选一个编号。

```bash
bash milli python tools/test_render_cpu.py
bash milli python tools/bench_render_cpu.py runs/thread-test --task 1 --repeat 2
```

每轮诊断使用固定布局、保持动作、三路相机、7 组曝光。输出 `comparison.json` 包含实际 CPU、各帧计时、首组与后六组均值、整条用时和逐张 RGB 摘要。程序直接比较 HDF5 中的像素、动作及观测摘要和判定。对照不一致时保留数据并以失败状态退出。跨设备和跨 Blender 版本请各自验证。

## 按需生成工业相机图像

Industrial 和 Everyday 的策略评测在 `rgb` 或 `rgb_proprio` 模式下可加 `--on-demand`。自定义计划使用布尔字段 `"on_demand": true`。默认仍生成全部计划曝光。固定计分卡仍使用完整曝光。

```bash
bash milli run base/01-ac-n00 runs/lazy --agent demand_probe:make --plugins examples --observation rgb_proprio --frames 24 --hz 20 --width 320 --samples 4 --stride 4 --render-threads 8 --on-demand
bash milli record-info runs/lazy
bash milli audit runs/lazy
```

保持原有步数、动作块、等待和空闲动作以及 stride。前端在每个原定曝光时刻冻结相机需要的物理状态。首次取像素时，一次生成该时刻整组相机图并缓存。同一曝光内的再次读取复用缓存。例如 stride 为 4 时，第 5、7 步都读取第 4 步状态。单独查询键名、时间或本体状态不会触发新渲染。原生 reset 照常生成首帧，录制还保留结束步对应的曝光。末步不在曝光边界时沿用最近计划曝光。

策略使用 `obs["images"][name]` 读取只读数组。图像容器实现 Mapping。需要普通字典或跨回调保存图像时，在当前回调内使用 `dict(obs["images"])` 或复制需要的数组。未取过的键在回调结束后不能再读取。原始 Python 环境可用 `milli_sim.environment(..., observation="rgb_proprio", on_demand=True)`，已保留的观察在本次 reset 周期内可延后取图。直接调用环境不会写审计文件。依赖墙钟时间的策略、先把所有输入序列化的中间件、额外深度通道和其他自定义传感器应先单独验证。每次查询都读图时可能没有加速。

CLI 自动录制 `milli-stream-2`。启动配置标明 `exposure_mode=on-demand-v1`。HDF5 中 `observations/exposure_s` 按原时钟推进，`data/image_tick` 指向源时刻，`data/image_index` 为 -1 表示本步未附图，读取方应先检查索引。`report.json` 的 `exposure_ticks` 列出有图的观察步。事件的 `deliveries` 记录各次实际读取的相机名和 RGB 摘要。审计重放全部动作并检查每步观测、相机回执和判定。未请求且未保留的曝光没有像素证据，因此稀疏归档和完整归档的观测链摘要可以不同。完整目录用 `milli audit` 复核。

以下命令对比同一策略和固定种子的两次运行。使用新的输出目录。第一个测试覆盖延迟和重复读取，第二个测试每 20 步读取一次。两者均使用真实渲染。

```bash
bash milli python tools/bench_exposure.py runs/pair --frames 24 --stride 4 --threads 8
bash milli python tools/bench_exposure.py runs/long --task 1 --frames 300 --stride 4 --threads 8 --read-every 20
bash milli python tools/test_demand_api.py
bash milli python tools/test_demand_cli.py
bash milli python tools/test_demand_record.py runs/long/01-demand
```

## 视频对应哪一刻

- **输入视频**来自实际送达策略或子技能的 RGB 帧。默认送达全部可用机载视角，可用 `--input-cameras head,left_wrist` 限定。策略对象或函数可定义 `milli_cameras(tick, available)`，逐次返回所需相机名序列。模型内部自行丢弃的画面无法从接口推断，请在这里声明。纯本体感知没有输入视频。`observations.h5` 仍可能保留其他机载传感器的原图。
- **全局视频**使用独立固定机位，只供回看。评测在复位及每个控制步后保存 MuJoCo 积分状态，并记录编译模型和变化的几何尺寸。渲染在独立副本上恢复原状态，校验状态字节、各刚体位姿和几何尺寸。期间不重放动作、不推进物理、不插值位姿。时间轴保留控制步、仿真时刻和请求对应的图像索引。视频覆盖 `[0,T)`，终态单存 PNG。零时长回合仅显示一帧，仿真时长仍为零。MP4 有损压缩，逐像素检查请读取原始 HDF5。
- `--video-renderer auto` 在有场景描述时使用 Cycles，其余使用 MuJoCo。快速预览选 `mujoco`，要求 Cycles 则选 `cycles`。默认 `--video-width 1280 --video-fps 25 --video-samples 4 --video-threads 2`，宽度须为 16 的倍数。每个采样时刻取当时或之前最近的已记录状态，保留原始时间戳。视频参数仅影响回看，不改变模型观测。

## 校验、修复与导入

```bash
bash milli verify-export runs/check
bash milli export --resume runs/check --only missing-media
bash milli export --resume runs/check --only report
bash milli export --source native=runs/raw --out runs/imported --input-cameras head,left_wrist
bash milli verify-export runs/imported --allow-incomplete
```

`verify-export` 检查原始证据、解码后的视频、时间轴和索引。另用 `audit` 进行单回合物理复算。修复沿用原始配置和已核验记录，不调用策略、不补造分数。更换配置需另起评测。任务失败也能产生完整记录。批量导出不完整时返回退出码 2。对应组缺少判决时，严格成功率为空，覆盖情况及上下界见 `summary.json`。

可重复传入 `--source 名称=目录` 对比本次构建下的多组原始评测。导入会复制记录，保留源目录。仅在确知策略使用的相机时声明输入。只有动作轨迹的数据无法生成可校验的全景。缺少状态或图像时会标明缺项。`--allow-incomplete` 接受已声明的缺项，仍校验现有证据。
