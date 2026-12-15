[![MILLI 毫厘](docs/media/overview.png)](https://milli-project.github.io/?lang=zh)

# 毫厘 · 机器人精密装配与检验基准

**机器人能否掌握最后一毫米？** MILLI 把精密安装、插接、锁紧、松脱和检验分成五项能力。即使网线插到底并留在端口里，推进途中一根手指失去接触也会触发失败。每项任务都能查看对应的物理检查。

[English](README.md) · [工位图册](https://milli-project.github.io/?lang=zh) · [下载含资产的 ZIP](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip) · [任务清单](docs/tasks.md) · [接口与评测说明](docs/guide.md)

## 在自己的电脑上运行

使用 x86-64 Linux，已在 Ubuntu 24.04 的 CPU 环境验证。安装 Bash、GCC、G++ 和 [uv](https://docs.astral.sh/uv/)。首次安装需要联网获取 Python 和依赖包。仿真运行无需 GPU、显示器、ROS、实机、私有服务器或模型权重。Windows 可使用 WSL2 中的 Ubuntu，建议将工程解压到 Linux 文件系统。

```bash
git clone --depth 1 https://github.com/milli-project/MILLI.git
cd MILLI
bash install.sh
bash milli demo runs/first
```

如果下载了 ZIP，解压并进入含有 `install.sh` 的目录，从第三行开始。只跑物理和计分可用 `bash install.sh --physics-only`，之后再执行完整安装添加相机渲染。

安装时会让夹爪保持不动两步，RJ45 应显示 `strict: false`。看到 `Physics and capture OK` 说明物理和采集自检通过。接着，默认示例让 AC-One 从料架提起双销检具的桥板，保持悬空。打开 `runs/first/verdict.json` 应能看到 11 项判据和 `strict: true`。每次运行选择新的输出目录。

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
- 33 份 AC-One 固定参考动作中有 32 份严格通过。失败包中有 33 个任务标签、32 组不同动作，部分为截段。请将这些示例与新策略的评测结果分开报告。

## 接入自己的方法

```bash
bash milli python examples/environment.py
bash milli run base/31-ac-n00 runs/probe --agent hold_policy:make --plugins examples --frames 3 --record
bash milli audit runs/probe
bash milli score catalog
```

[示例策略](examples/hold_policy.py)演示单次动作、动作序列和技能分发。加入 `--frames` 会将本次运行标为短诊断。正式评测应使用完整动作预算并保留清单和结果目录。可以选择机载 RGB、RGB 加本体感知、本体感知或单独的特权状态。详细方式见[运行与计分](docs/guide.md)。

本仓库还提供[桌面进度组件源码](desktop/widget)。MILLI 原创部分采用 [MIT 许可](LICENSE)，第三方模型、素材及衍生资产的署名和条款见[来源清单](THIRD_PARTY.md)。仿真里的接触、锁止和承力检查只能说明所建模型内的情况。
