[![MILLI 毫厘](docs/media/overview.png)](https://milli-project.github.io/?lang=zh)

# 毫厘 · 机器人精密装配与检验基准

**机器人能否掌握最后一毫米？** MILLI 把精密安装、插接、锁紧、松脱和检验分成五项能力。即使网线插到底并留在端口里，推进途中一根手指失去接触也会触发失败。每项任务都能查看对应的物理检查。

[English](README.md) · [工位图册](https://milli-project.github.io/?lang=zh) · [下载 v1.2.0](https://github.com/milli-project/MILLI/releases/tag/v1.2.0) · [任务清单](docs/tasks.md) · [接口与评测说明](docs/guide.md)

## 在自己的电脑上运行

MILLI 支持Linux（x86-64、ARM64）、macOS（Apple 芯片、Intel）和 Windows x64，物理仿真和机载相机渲染都能用 CPU 完成。首次安装需要联网获取依赖，无需 GPU、显示器、ROS、实机、私有服务器或模型权重。

### Windows x64

下载 [**Windows 版压缩包，含模型与 28 个预编译动态库**](https://github.com/milli-project/MILLI/releases/download/v1.2.0/MILLI-v1.2.0-windows-x64.zip)，解压到可写目录。准备好 [uv](https://docs.astral.sh/uv/) 后，在能看到 `install.cmd` 的文件夹里打开 PowerShell。

```powershell
.\install.cmd
.\milli.cmd demo runs\first
.\milli.cmd render runs\cameras
```

这个包无需 WSL 和 C++ 编译器。从 Git 克隆源码时需要安装 Visual Studio 2022 的 C++ x64 工具，运行命令相同。文中其他 Bash 示例在 PowerShell 下可将 `bash milli` 换成 `.\milli.cmd`。[Windows 中文指南](docs/windows.zh-CN.md)包含详细安装方式、回放差异、接入模型和计分命令。

### Linux 和 macOS

准备好 [uv](https://docs.astral.sh/uv/)。两个系统共用[**含本体和工位资产的源码包**](https://github.com/milli-project/MILLI/releases/download/v1.2.0/MILLI-v1.2.0-source.zip)。解压后在包含 `install.sh` 的目录打开终端，从第三行开始执行。

- **Linux x86-64 和 ARM64** 均需 GCC 和 G++。Ubuntu 24.04 ARM64 可自动在项目内准备 Blender 相机环境。
- **Apple 芯片和 Intel Mac** 均需 Apple 命令行工具。首次可用 `xcode-select --install` 安装。Apple 芯片请使用原生 arm64 终端。

[Linux 和 macOS 安装指南](docs/platforms.zh-CN.md)列出了环境要求、相机差异以及回放判决的读法。

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
bash install.sh
bash milli demo runs/first
```

### 第一次运行应该看到什么

安装自检让 RJ45 夹爪保持不动两步，预期看到 `strict: false` 和 `Physics and capture OK`。默认示例则让 AC-One 从料架提起双销检具的桥板并稳定悬停，共执行 1,963 步。打开 `runs/first/verdict.json`，检查 11 项判据和 `strict: true`。示例执行固定指令，不计入策略成绩。

两个安装入口都接受 `--physics-only`。只装物理和计分后，重新完整安装即可添加相机渲染。每次运行选择新的输出目录。

## 查看工位和机器人视野

```bash
bash milli tasks
bash milli station 2
bash milli render runs/usb-c --key base/02-ac-n00
bash milli record-info runs/usb-c
```

| AC-One 头部 | 左腕 |
|:--:|:--:|
| ![头部相机](docs/media/usb-c-head.png) | ![左腕相机](docs/media/usb-c-left_wrist.png) |

以上为录制文件中的原始机载画面。PNG 保存在 `runs/usb-c/frames/`，来自头部和左腕。相机组合随本体和工位变化，详见[逐项相机表](runner/data/camera-map.csv)。

## 复现完整动作与失败案例

```bash
bash milli demo runs/seat --number 33
bash milli demo runs/ethernet --number 1
bash milli criteria 1
bash milli python diagnostics/failures/failures.py compare 2 runner
```

第 33 项是双销落座。第 1 项为 RJ45 的严格失败案例。每次回放都会重新执行动作并检查逐步观测、奖励和最终物理判决。同一组动作在不同 CPU 或数学库上可能出现浮点差异。用 `bash milli example 1 --json` 可以只查看历史记录。

- 15 个工位共 33 项任务，覆盖 45 种任务与本体组合。AC-One 覆盖全部任务，PiPER、L5 和 Panda 覆盖网线、USB-C、USB-A 和 ICSP 排针。
- 948 条注册配置中有 934 条可启动，14 条因视野或逆运动学条件排除。基础部分的 688 条配置按物理起点归并为 388 组。扩展部分包含 49 个四本体共用布局以及额外的排针案例。
- Linux x86-64 原始记录中，33 份 AC-One 固定参考动作有 32 份严格通过。失败包中有 33 个任务标签、32 组不同动作，部分为截段。请将这些示例与新策略的评测结果分开报告。

## 接入自己的方法

```bash
bash milli python examples/environment.py
bash milli run base/31-ac-n00 runs/probe --agent hold_policy:make --plugins examples --frames 3 --record
bash milli audit runs/probe
bash milli score catalog
```

[示例策略](examples/hold_policy.py)演示单次动作、动作序列和技能分发。加入 `--frames` 会将本次运行标为短诊断。正式评测应使用完整动作预算并保留清单和结果目录。可以选择机载 RGB、RGB 加本体感知、本体感知或单独的特权状态。详细方式见[运行与计分](docs/guide.md)。

本仓库还提供[桌面进度组件源码](desktop/widget)。MILLI 原创部分采用 [MIT 许可](LICENSE)，第三方模型、素材及衍生资产的署名和条款见[来源清单](THIRD_PARTY.md)。仿真里的接触、锁止和承力检查只能说明所建模型内的情况。
