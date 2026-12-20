<p align="center">
  <a href="https://milli-project.github.io/?lang=zh">
    <picture>
      <source media="(prefers-color-scheme: dark) and (max-width: 680px)" srcset="docs/media/readme/hero-zh-compact-dark.png">
      <source media="(prefers-color-scheme: dark)" srcset="docs/media/readme/hero-zh-dark.png">
      <source media="(max-width: 680px)" srcset="docs/media/readme/hero-zh-compact.png">
      <img src="docs/media/readme/hero-zh.png" width="100%" alt="MILLI · 机器人精细操作评测基准">
    </picture>
  </a>
</p>
<p align="center">工业与日常场景共 <strong>63 项任务</strong>，覆盖 13 种机器人和 5 项操作能力。</p>
<p align="center"><a href="https://milli-project.github.io/?lang=zh">项目主页</a> &emsp; <a href="https://milli-project.github.io/?lang=zh#library">任务库</a> &emsp; <a href="https://milli-project.github.io/?lang=zh#matrix">能力矩阵</a> &emsp; <a href="https://milli-project.github.io/?lang=zh#protocol">评分公式</a> &emsp; <a href="#快速开始">快速开始</a> &emsp; <a href="README.md">English</a></p>

[![工业与日常任务的仿真回放，点击进入任务库](docs/media/readme/wall.webp)](https://milli-project.github.io/?lang=zh#library)

在[轴承工位](https://milli-project.github.io/?lang=zh#workcells/10/0/ac/head)，机器人要把轴承套上立轴，单边间隙只有 **14 µm**。换到[键盘前](https://milli-project.github.io/?lang=zh#workcells/everyday/keycap/ac)，它要装好键帽，再按下去检验回弹。MILLI 在仿真中用同一套规则衡量两次操作的结果，单独报告安全合规率。

## 快速开始

先安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)，再[下载当前源码与仿真资产](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip)并解压，或克隆仓库。

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
```

| [Windows · x64](docs/windows.zh-CN.md) | [Linux · x86-64 和 ARM64](docs/platforms.zh-CN.md) | [macOS · Apple Silicon 和 Intel](docs/platforms.zh-CN.md) |
| :--- | :--- | :--- |
| 使用 PowerShell 和 Visual Studio 2022 C++ x64 构建工具。 | 安装 GCC 和 G++。Ubuntu 24.04 ARM64 可由脚本在本地准备 Blender。 | 安装 Apple 命令行工具。Apple Silicon 请使用原生终端。 |
| `.\install.cmd` | `bash install.sh` | `bash install.sh` |
| `.\milli.cmd score catalog --unified` | `bash milli score catalog --unified` | `bash milli score catalog --unified` |

**查看第一份报告**。在项目根目录运行以下短测。每次运行请使用新的输出目录。PowerShell 用户将下文的 `bash milli` 换成 `.\milli.cmd`。

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

在浏览器打开 **`runs/check/report.html`**。示例在三个工位分别保持原姿态四个控制步，用来检查采集、回放和报告。正式评分需要完整的任务时限。

## 任务库

[能力矩阵](https://milli-project.github.io/?lang=zh#matrix)涵盖 **33 项工业任务**和 **30 项日常任务**。一项任务可以同时考查多种能力。点击表中的示例可逐帧查看回放，对照物理公差和评分判据。

| 能力 | 工业 | 日常 | 合计 |
| :--- | :--- | :--- | ---: |
| [安装定位](https://milli-project.github.io/?lang=zh#tasks/mounting) | 23 · [镜片落座](https://milli-project.github.io/?lang=zh#workcells/12/1/ac/head) | 8 · [安装相机镜头](https://milli-project.github.io/?lang=zh#workcells/everyday/lens/ac) | **31** |
| [插接](https://milli-project.github.io/?lang=zh#tasks/insertion) | 19 · [接入 USB-C 电源](https://milli-project.github.io/?lang=zh#workcells/2/0/ac/head) | 24 · [笔记本电脑接线](https://milli-project.github.io/?lang=zh#workcells/everyday/mac-usb/ac) | **43** |
| [锁紧](https://milli-project.github.io/?lang=zh#tasks/locking) | 19 · [锁紧排线](https://milli-project.github.io/?lang=zh#workcells/6/0/ac/head) | 9 · [旋紧瓶盖](https://milli-project.github.io/?lang=zh#workcells/everyday/bottle/ac) | **28** |
| [松脱](https://milli-project.github.io/?lang=zh#tasks/loosening) | 4 · [反拧 M3 螺钉](https://milli-project.github.io/?lang=zh#workcells/4/2/ac/head) | 9 · [钥匙开柜门](https://milli-project.github.io/?lang=zh#workcells/everyday/cabinet/ac) | **13** |
| [主动检验](https://milli-project.github.io/?lang=zh#tasks/inspection) | 7 · [检具触测](https://milli-project.github.io/?lang=zh#workcells/15/0/ac/head) | 2 · [键帽回弹](https://milli-project.github.io/?lang=zh#workcells/everyday/keycap/ac) | **9** |

[AC-One](https://milli-project.github.io/?lang=zh#robots/ac) 支持全部 63 项任务，PiPER、L5 和 Panda 各支持 34 项，其余 9 种机器人各支持全部 30 项日常任务，共 **435 个任务与机器人组合**。[回放库](https://milli-project.github.io/?lang=zh#workcells)收录了其中 6 种机器人的 225 段示例，也包含失败尝试。

## 统一评分

[评测协议 `milli-63-v4`](docs/protocol-v2.zh-CN.md) 允许在时限内重新抓取或重试。以 [RJ45 网线](https://milli-project.github.io/?lang=zh#workcells/1/0/ac/head)为例，重新抓取后，最终装配仍须满足八路触点导通、锁舌扣合和外部回拉要求。插到位却一拉就脱的网线可以获得部分分数，但该回合功能判定为失败。

| 指标 | 含义 | `evaluation.json` 中的 `summary.scorecard.groups[]` |
| :--- | :--- | :--- |
| **MILLI 分数** | 按实际操作结果衡量各项能力的完成程度，取值 0–100 | `milli_score` |
| **功能成功率** | 通过适用能力判据、必要质量条件和外部验收的比例 | `functional_rate` |
| **安全合规率** | 满足安全限制的比例，与功能判定独立统计 | `safety_rate` |

$$
S_{\mathrm{MILLI}}=\frac{1}{|\mathcal D|}\sum_{d\in\mathcal D}\frac{1}{|\mathcal T_d|}\sum_{t\in\mathcal T_d} B_{td}
$$

$B_{td}$ 表示任务 $t$ 在能力 $d$ 上的回合均分。先对涉及该能力的任务集合 $\mathcal T_d$ 等权平均，再对覆盖的能力集合 $\mathcal D$ 等权平均。功能成功率和安全合规率都先按任务统计，再按任务等权平均。

单条判据通过得 100 分，未通过但有实测进展时最高得 95 分，确认未到达得零分。缺少必要证据时，受影响的结果留空。每条计分判据只计入一项能力。静止、松手等状态必须有实际进展为证才能得分。

[评分公式](https://milli-project.github.io/?lang=zh#protocol) &ensp;·&ensp; [判据归属](milli_eval/outcomes.py) &ensp;·&ensp; [milli.points/3](milli_eval/points.py) &ensp;·&ensp; [评分测试](tools/test_points.py)

## 评测自己的策略

从 [Python 环境](examples/environment.py)和[示例策略](examples/hold_policy.py)入手。以下命令让 AC-One 使用保持原姿态的策略，每项任务运行一个完整回合。接入自己的策略时，将 `hold_policy:make` 和 `examples` 改为对应的策略工厂和插件目录。

```bash
bash milli score plan unified runs/plan63 --arm ac --episodes 1 --seed 0 --observation proprio
bash milli score verify runs/plan63
bash milli eval --plan runs/plan63 --out runs/eval63 --agent hold_policy:make --plugins examples --video-renderer mujoco
bash milli verify-export runs/eval63
bash milli score report runs/plan63 runs/eval63 runs/scores63 --require-complete
```

在 **`runs/eval63/report.html`** 中逐条核对判据。核验后的报告和分数表保存在 **`runs/scores63/report.json`** 与 **`runs/scores63/scores.csv`**。比较策略时须使用相同的计划、机器人、输入、控制设置和时限。规则更新后请重新生成计划。

- **先试两个任务**。在创建计划的命令末尾添加 `--task 2 --task life/lens`，即可同时评测 USB-C 和相机镜头。报告结果时请注明任务与能力覆盖范围。
- **视觉策略**。用 `--observation rgb_proprio` 创建新计划。重置环境后读取 `port.active_sides` 确定动作顺序。参阅[评测与视频导出](docs/evaluation.zh-CN.md)和[随机布局](docs/random-layouts.zh-CN.md)。
- **批量数据采集**。[按 task/case/episode 组织并验证数据集](docs/collection.zh-CN.md)，支持每回合独立 seed、子进程隔离、断点恢复和完整录制校验。
- **策略接入**。[LeRobot ACT](docs/lerobot.zh-CN.md) · [XPolicyLab](docs/xpolicylab.zh-CN.md) · [独立模型进程](link/)

## 仿真环境与机器人

<details>
<summary><strong>可编辑 MJCF 场景与机器人模型</strong></summary>

浏览 [210 个资产](assets/)、[45 个可编辑布局](scenes/)和 [13 种机器人模型](assets/robots/)。机器人模型包含网格和相机几何，加载时会核对对应的 HDF5 参考快照。

```bash
bash milli python -m tools.scene --list
bash milli python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1
```

[场景示例](examples/scene.py) · [编辑场景](docs/scenes.zh-CN.md) · [机器人资产](engine/milli_robots/ASSETS.zh-CN.md) · [工业任务](docs/tasks.md) · [日常任务](docs/everyday.zh-CN.md)

</details>

<details>
<summary><strong>机载相机与控制臂选择</strong></summary>

单臂机器人提供头部和腕部视角，双臂机器人提供头部和双腕视角。AC-One 使用 `--views mounted` 获取全部相机画面，单臂操作时可用 `--views active` 只保留头部和操作侧腕部。用 `--hand auto|left|right` 选择控制臂，并从 `port.control_hand` 读取结果。

[![同一 RJ45 工位，分别用 AC-One 左臂和右臂操作时的机载画面](docs/media/rj45-mounted-zh.webp)](https://milli-project.github.io/?lang=zh#workcells/1/0/ac/left_wrist)

[相机配置表](runner/data/camera-map.csv) · [相机结构](docs/robot-cameras.pdf) · [机器人接口](docs/robot-interface.zh-CN.md) · [耳机接触力](docs/airpods-pro.zh-CN.md)

</details>

<details>
<summary><strong>安装检查、固定用例与历史版本</strong></summary>

两个安装脚本均支持 `--physics-only`。启用 RGB 和录像时请重新执行完整安装。参阅[安装要求](docs/guide.md#installation)和[验证命令](docs/guide.md#verification)。[v1.3.0 安装包](https://github.com/milli-project/MILLI/releases/tag/v1.3.0) 保留了当时的模型，运行 v4 请使用当前源码。

[工业固定用例表](runner/data/index.csv)登记了 934 条可运行配置及 14 条排除记录。688 条基础配置对应 [388 组初态](runner/data/MILLI-starts-388.csv)，另有 246 条扩展配置。运行 `bash milli demo runs/first` 可在本机重放固定指令。查看 `verdict.json` 和[失败样例](diagnostics/failures/)时，请把历史回放与策略评测分开。

</details>

## 引用与许可

[引用 MILLI](https://milli-project.github.io/?lang=zh#cite) 时请注明源码提交、计划、机器人、观测配置和协议版本。原创代码与示例采用 [MIT 许可](LICENSE)。再分发模型和材料时请保留[第三方声明](THIRD_PARTY.md)。
