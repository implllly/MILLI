<p align="center">
  <a href="https://milli-project.github.io/?lang=zh#workcells/10/0/ac/head">
    <picture>
      <source media="(max-width: 660px)" srcset="docs/media/readme/milli-zh-compact.webp">
      <img src="docs/media/readme/milli-zh.webp" width="100%" alt="毫厘 MILLI · 机器人能否掌握最后一毫米？精密装配与检验基准，15 个工位、33 项任务、4 种机器人、934 个可运行配置。右侧为轴承、挡圈与立轴的分解示意图。">
    </picture>
  </a>
</p>

<p align="center">
  <a href="README.md" lang="en" title="English README">English</a>&ensp;
  <strong><a href="https://milli-project.github.io/?lang=zh#workcells" title="浏览全部 15 个工位">工位</a></strong>&ensp;
  <a href="https://milli-project.github.io/?lang=zh#environments" title="观看仿真视频">视频</a>&ensp;
  <a href="https://github.com/milli-project/MILLI/releases/tag/v1.3.0" title="下载 MILLI v1.3.0">下载</a>&ensp;
  <a href="docs/guide.md" title="开发指南（英文）">指南</a>
</p>

**毫厘（MILLI）** 在仿真中评测安装、插接、锁紧、松脱和检验五项能力。以[轴承工位](https://milli-project.github.io/?lang=zh#workcells/10/0/ac/head)为例，20&nbsp;mm 的轴承内孔套在 19.972&nbsp;mm 的立轴上，**单边间隙仅 14&nbsp;µm**。机器人要让轴承落座，装好挡圈，还要通过轴向拉力测试。

<p align="center">
  <a href="https://milli-project.github.io/?lang=zh#matrix">
    <picture>
      <source media="(max-width: 660px)" srcset="docs/media/readme/skills-zh-compact.webp">
      <img src="docs/media/readme/skills-zh.webp" width="100%" alt="打开五项能力矩阵。AC-One 机载相机拍摄的光学镜片、USB-C 插头、排线锁扣、M3 螺钉和双销检具仿真画面。">
    </picture>
  </a>
</p>

AC-One 覆盖[全部 33 项工业任务](docs/tasks.md)。PiPER、L5 和 Panda 也能操作 RJ45、USB-C、USB-A 和 ICSP 排针，合计 [45 种任务与本体组合](runner/data/MILLI-v1.0-robots.csv)。物理仿真使用 MuJoCo，机载相机画面由 Blender 渲染。

当前源码包含 [13 款独立 MJCF 机器人模型](assets/robots/)，均带相机外壳和碰撞体。MILLI 加载 `assets/robots/<id>/model.xml` 和同目录的 `asset.json`、`meshes/`，同时校验对应的 HDF5 参考快照。[原六款相机与碰撞体图册（PDF）](docs/robot-cameras.pdf) · [机器人模型与快照说明](engine/milli_robots/ASSETS.zh-CN.md)

## 可编辑 MJCF 场景

[分类资产库](assets/) · [场景模板](scenes/) · [场景增删、保存与导出](docs/scenes.zh-CN.md)

在仓库根目录运行 `python -m tools.scene --list` 查看 9 类共 210 项资产。用 `python -m tools.scene scenes/industrial/bearing.json --view` 打开轴承工位。通过 `from milli_sim import Scene` 在 Python 中构建场景。45 个模板默认带标定机械臂和工位工具，`--unmounted` 可只加载工件和夹具。使用 `python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1` 可进入原生任务，执行一次保持动作并查看判分。

## MILLI 统一五维评测

[统一评测说明](docs/evaluation.zh-CN.md#63-项任务的统一五维评测) · 33 项工业任务与 30 项生活任务共用一份计划。运行 `bash milli score catalog --unified` 查看 63 项任务、支持的本体和分项判据。用 `bash milli score plan unified runs/plan63 --arm ac` 生成复现计划。[MILLI Evaluation Protocol v4](docs/protocol-v2.zh-CN.md) 按任务结果统计功能成功率，报告安装、插接、锁紧、松脱和主动检验五项能力。安全合规率单列。完整预算且五维证据齐全时给出百分制综合分。

## MILLI Everyday · 生活精细操作

[24 项可选扩展场景](docs/everyday-extension.zh-CN.md)覆盖接电、换芯、开锁、绿萝养护等操作。运行 `milli life expansion` 查看任务名、指令和本体。

[**观看六项任务**](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head) · [切换机载视角](https://milli-project.github.io/everyday/?lang=zh#cameras/lens/dual_piper/left_wrist/operation) · [逐项结果](https://milli-project.github.io/everyday/?lang=zh#records/zipper/panda/head) · [接入评测](docs/everyday.zh-CN.md)

[![六个仿真回放近景。装镜头、放回耳机、装六孔活页、补订书钉、拉合拉链、装回绒毛滤网。](docs/media/everyday/workcells.webp)](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head)

当前源码中的 [30 项 Everyday 任务均可选 13 款本体](docs/everyday.zh-CN.md#机器人与相机)。原版回放展示 **6 项任务与 6 款本体**，包括双臂 PiPER 和天机 Marvin Pro。单臂接收头部和腕部两路画面，双臂接收头部、左腕和右腕三路。外部机位只在评测结束后用于回放。[工程示例](docs/media/everyday/evidence.json)使用已知物体位姿，仅用于工程验证。

**AirPods Pro 归盒** · [对照视频和接触力](https://milli-project.github.io/everyday/?lang=zh#replay/earbuds/tianji/head) · [标定指南](docs/airpods-pro.zh-CN.md)

查看磁吸、弹片接合和推盖力矩。2 kHz 受力记录可逐点复算，默认参数尚无实物测力验证。

[源码与资产](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) · [Windows x64](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) · [离线预览页](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-everyday.zip)

## 快速开始 · 工业任务

使用独立 MJCF 资产时，请从当前源码安装。下方的 v1.3.0 压缩包保留该版原有资产。先安装 [uv](https://docs.astral.sh/uv/)，再在可写的项目根目录执行命令。首次安装需要联网。仿真和渲染均可在 CPU 上运行，无需显示器、GPU、ROS、实机或模型权重。

### Linux 和 macOS

[**下载源码与仿真资产**](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) · [Linux 和 macOS 安装指南](docs/platforms.zh-CN.md)

Linux x86-64 和 ARM64 需安装 GCC 和 G++。Intel 和 Apple 芯片 Mac 需安装 Apple 命令行工具。

```bash
bash install.sh
bash milli demo runs/first
```

### Windows x64

[**下载 Windows 版**](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) · [Windows 安装指南](docs/windows.zh-CN.md)

请使用 PowerShell。发行包内含 28 个预编译 DLL，无需 WSL 或编译器。

```powershell
.\install.cmd
.\milli.cmd demo runs\first
```

<details>
<summary><strong>源码安装、纯物理模式与自检</strong></summary>

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
```

克隆后运行上方对应系统的安装命令。Windows 从源码编译需要 Visual Studio 2022 C++ x64 工具。Ubuntu 24.04 ARM64 可以由安装器在项目内准备 Blender。Apple 芯片 Mac 请使用原生终端。macOS 若缺少命令行工具，可执行 `xcode-select --install`。

两个安装入口都支持 `--physics-only`，之后重新完整安装即可启用 RGB。完整安装的自检让夹爪握住网线插头，保持不动两步。依次看到 `strict: false` 和 `Physics and capture OK` 属于预期结果。

[系统依赖](docs/guide.md#installation) · [复核命令](docs/guide.md#verification) · [SHA-256 校验值](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt)

</details>

## 读懂一次判决

打开 `runs/first/verdict.json`，先看 `strict` 和 `failed`。第一次回放中，机器人提起了桥板。再试试插网线，对照当前回放结果和 `criteria` 打印的历史判据。

```bash
bash milli demo runs/rj45 --number 1
bash milli criteria 1
```

每次运行请使用新的输出目录。在 PowerShell 里，将 `bash milli` 换成 `.\milli.cmd`。

| AC-One 归档回放 | 原始判决依据 |
| :--- | :--- |
| [提起桥板](https://milli-project.github.io/?lang=zh#workcells/15/1/ac/head)<br>**通过**&nbsp;11/11 | 执行 1,963 条指令后，机器人将桥板稳定地悬在料座上方。 |
| [插入网线](https://milli-project.github.io/?lang=zh#workcells/1/0/ac/head)<br>**失败**&nbsp;6/7 | 插头留在端口里，终局奖励为 1。但推进时一侧夹指失去接触，未通过 `control` 检查。 |

[原始判据表](runner/data/metrics.csv)保留归档结果。按[当前接触和保持要求](docs/evaluation.zh-CN.md#接触复测与连续保持)，归档网线轨迹的 9 次单步失力合计 0.225 毫秒，满足新夹持条件。重新回放时以当前模型实测为准。固定参考指令不能用于估计策略成功率。

<details>
<summary><strong>参考回放、失败案例与共享初态</strong></summary>

- 33 份 AC-One 原始参考回放中，32 份严格通过，RJ45 插接未通过。[失败反例包](diagnostics/failures)覆盖 33 个任务标签，包含 32 组不同的动作序列，其中部分为截段。
- [注册表](runner/data/index.csv)列出 934 个可运行配置和 14 个排除项。688 个基础配置共用 [388 组物理初态](runner/data/MILLI-starts-388.csv)。扩展配置中有 49 个布局供四种本体共用。统计独立试验次数时需考虑初态复用。
- 各平台均使用当前模型执行示例动作，再复核本机生成的新轨迹。原归档成绩只供查阅。02 和 03 的示例使用已停用的 800 Hz，可用 `milli example 2 --json` 查看记录。

```bash
bash milli demo runs/both-pins --number 33
bash milli example 1 --json
bash milli python diagnostics/failures/failures.py compare 2 runner
```

</details>

## 查看机载相机画面

[![RJ45 同一固定摆位，左臂和右臂操作时的头部、左腕与右腕视角](docs/media/rj45-mounted-zh.webp)](https://milli-project.github.io/?lang=zh#workcells/1/0/ac/left_wrist)

**AC-One · RJ45**　固定的是工件摆位和种子。视觉观测同时给出 `head`、`left_wrist`、`right_wrist`。操作臂由 `--hand auto|left|right` 单独选择，策略从 `port.control_hand` 读取实际动作通道。

```bash
bash milli cameras base/01-ac-n08
bash milli render runs/rj45 --key base/01-ac-n08 --hand left
bash milli record-info runs/rj45
```

在 `runs/rj45/frames/` 查看三路同步画面。[按用例查相机与可选操作臂](runner/data/camera-map.csv) · [接入左臂模型](docs/guide.md#ac-one-camera-and-arm-selection) · [USB-C 三路视角](https://milli-project.github.io/?lang=zh#workcells/2/0/ac/left_wrist/base)

## 接入自己的策略

Industrial 和 Everyday 共用 [机器人接口 milli.robot/1](docs/robot-interface.zh-CN.md)。使用统一的任务 ID 和机器人 ID 打开环境，复位后按 `port.active_sides` 的顺序发送动作。升级后请重新生成评测计划和动作数据。

[用 LeRobot ACT 训练并评测 AC-One 的 RJ45 插接](docs/lerobot.zh-CN.md)。可从 MILLI 加载检查点生成评测报告，也可从 LeRobot 调用 MILLI 环境。

**[评测与视频导出](docs/evaluation.zh-CN.md)** · 在当前源码下运行 `bash milli eval --plan examples/eval.json --out runs/check`，打开 `runs/check/report.html` 即可对照全局视角与策略收到的机载画面。直接查看视频可进入 `videos/global/` 和 `videos/inputs/`，逐回合数据见 `episodes.csv`。

**查看三级成绩单** · 63 项任务共用[百分制评分](docs/protocol-v2.zh-CN.md#三级百分制)。打开 `runs/check/report.html`，首页并列显示 MILLI 综合分、五维能力分与功能成功率。选择任务查看均分，点击柱条检查单回合得分、实测值和同步回放。相同成绩自动写入 [`evaluation.json`](docs/evaluation.zh-CN.md#读懂-evaluationjson) 与 `episodes.csv`。

**主分支新增随机布局** · [下载当前源码](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip) · [布局与控制说明](docs/random-layouts.zh-CN.md)

安装当前源码后，运行 `bash milli test 1 runs/new --agent hold --frames 2 --record`，Windows 用 `.\milli.cmd test 1 runs\new --agent hold --frames 2 --record`。省略种子每轮新摆，指定 `--seed 42` 可以复测。31 个任务默认从各自本体的待机位起步，加 `--posture ready` 可在相同摆位下对照预抓取起点。06 和 07 保留 M3 接触交接。固定 `run` 按登记的工位起步。旧示范保留录制时的操作臂。

先运行 [Python 环境示例](examples/environment.py)，再参照[示例策略](examples/hold_policy.py)接入自己的模型。接口支持 Gymnasium 风格的单步交互、动作序列、技能分发和[独立模型进程](link)。观测可选机载 RGB、本体感知或两者组合。使用特权状态时请单独报告成绩。

[将 MILLI 接入 XPolicyLab](docs/xpolicylab.zh-CN.md)。运行 `bash milli xpl setup` 注册基准后，将策略自带的 `eval.sh` 的第一个参数设为 `MILLI`。通过 `bash milli xpl tasks` 查询可用任务和机器人。

```bash
bash milli python examples/environment.py
bash milli score catalog
```

<details>
<summary><strong>用三帧录制检查策略接口</strong></summary>

按终端选择一组命令。示例策略连续三帧保持关节目标值，用于检查接口，结果不计入正式成绩。

```bash
bash milli run base/31-ac-n00 \
  runs/probe --agent hold_policy:make \
  --plugins examples --frames 3 --record
bash milli audit runs/probe
```

```powershell
.\milli.cmd run base/31-ac-n00 `
  runs\probe --agent hold_policy:make `
  --plugins examples --frames 3 --record
.\milli.cmd audit runs\probe
```

</details>

[正式评测](docs/guide.md#recording-and-scoring)请使用完整动作预算，并报告提交版本、任务配置、本体、观测与指令模式、控制频率、数据划分、排除项和覆盖率。仿真结果不能证明真实机械公差或实机安全性。

## 引用与许可

[项目 BibTeX](https://milli-project.github.io/?lang=zh#cite) · [指标手册](https://milli-project.github.io/data/MILLI-report.pdf) · [Windows 桌面进度组件](desktop/widget)

v1.3.0 保留原任务键和物理判据。请按版本、传感器组合及操作臂设置分别报告结果。原创代码和示例采用 [MIT 许可](LICENSE)。分发模型和素材时请保留[第三方来源与许可](THIRD_PARTY.md)。
