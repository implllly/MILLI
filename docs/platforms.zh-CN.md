# 在 Linux 和 macOS 上运行 MILLI

[English](platforms.md) · [Windows x64 指南](windows.zh-CN.md) · [接入策略和计分](guide.md)

Linux 和 macOS 共用一份[源码与工位资产](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip)。下载后在目标机器上解压到新的可写目录，预留数 GB 空间安装依赖并保存记录。也可以直接克隆仓库。校验 ZIP 时，Linux 使用 `sha256sum`，macOS 使用 `shasum -a 256`，与[发行包摘要](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt)对照。

## 1. 选择本机环境

安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)，在终端执行 `uname -sm`。

| 系统输出 | 基本条件 | 机载相机 |
|---|---|---|
| Linux x86_64 | GCC、G++ 及 [Ubuntu 依赖](guide.md#installation) | Blender 4.5.3 |
| Linux aarch64 | GCC、G++，Ubuntu 24.04 的 universe 软件包索引或已有的 Blender | 原生 Blender 4.x，Spark 和 Thor 实测为 4.0.2 |
| Darwin arm64 | Apple 命令行工具，Apple 芯片原生终端 | Blender 4.5.3 |
| Darwin x86_64 | Intel 处理器和 Apple 命令行工具 | Blender 4.5.3 |

如果 `xcrun --find clang` 找不到编译器，在 Mac 上执行 `xcode-select --install`。Apple 芯片请关闭以 Rosetta 打开的终端，重新使用原生终端。安装器会检查进程与 Python 的架构。Mac 测试环境为 macOS 15。仿真和图像采集使用 CPU，无需虚拟机、显示器、GPU、ROS 或真实机械臂。

## 2. 安装和运行

在能看到 `install.sh` 的目录运行以下命令。

```bash
bash install.sh
bash milli demo runs/first
bash milli render runs/usb --key base/02-ac-n00
bash milli record-info runs/usb
```

首次安装需要联网。安装器会编译 28 个原生库，校验 MuJoCo 3.16.0 的二进制接口，再让夹爪在网线工位保持两步。此时出现 `strict: false` 和 `Physics and capture OK` 符合预期。只运行物理和计分时可用 `bash install.sh --physics-only`，以后重新完整安装即可启用相机。每次运行请指定新的输出目录。

- 打开 `runs/first/verdict.json` 查看双销检具桥板提起的判决。示例执行 1,963 条固定动作，预期通过 11 项检查。运行 `bash milli demo runs/cable --number 1` 可查看网线反例。插头仍留在端口，终局奖励为 1，但推进时失去有效夹持。请查看 `strict` 和 `failed`。
- `runs/usb/observations.h5` 保存一次保持动作前后同步采集的两组画面。打开 `runs/usb/frames/` 可看到头部、左腕和右腕的相机原图。这里的保持动作只检查采集。
- `bash milli check-tasks` 检查 33 项基础任务和 4 个附加用例的重置、单步执行与判决。`bash milli python tools/check_grippers.py` 核对 PiPER、L5 和 Panda 的 USB-C 标定摘要，并检查能否拒绝对指端接触几何的修改。这两项检查都不统计策略成功率。

## 不同平台的注意事项

**Linux ARM64**　安装器优先使用 PATH 里的 `blender`。若未找到，Ubuntu 24.04 上会通过系统 `python3-apt` 查询缺失的依赖，按受信任的 Ubuntu 索引逐个核验下载包的 SHA-256，再用 `dpkg-deb` 解包到 `engine/optics/arm`。这一过程需要 `/usr/bin/python3`、`dpkg-deb` 和有效的软件包索引，不会改动系统包。可将 `MILLI_UBUNTU_MIRROR` 设为以 `/ubuntu-ports` 结尾的 HTTPS 镜像地址。若编译器装在自己的目录中，可以用 `CXX=/path/to/g++ bash install.sh` 指定可执行文件。

已有 Blender 时，可用 `MILLI_BLENDER=/path/to/blender bash install.sh`。需要带 Cycles 和 Python 3.11 或 3.12 的 Blender 4.x。相机会输出线性颜色、反照率和法线，由单独的 CPU 进程降噪。也可将 `MILLI_OIDN_ARCHIVE` 指向本地的 [Open Image Denoise 2.4.1](https://conda.anaconda.org/conda-forge/linux-aarch64/openimagedenoise-2.4.1-h2543447_1.conda) 文件，安装器同样会核对摘要。各平台共用相机安装位姿、名称和采集时刻。不同 Blender 版本的像素值可能有差异。

**Intel Mac**　安装器默认下载 MILLI 为 Intel Mac 编译的 MuJoCo 3.16.0 Python 绑定并校验 SHA-256。也可将 `MILLI_INTEL_WHEEL` 指向[同一文件](https://github.com/milli-project/MILLI/releases/download/v1.2.0/mujoco-3.16.0-cp310-cp310-macosx_11_0_x86_64.whl)的本地副本。校验失败时安装会停止。

若预编译包无法下载，或显式执行 `MILLI_MUJOCO_SOURCE=1 bash install.sh`，安装器会核验 [MuJoCo 3.16.0 的 macOS SDK](https://github.com/google-deepmind/mujoco/releases/tag/3.16.0) 和 [Python 源码包](https://pypi.org/project/mujoco/3.16.0/#files)，只读挂载 SDK，使用 Apple Clang 编译，卸载磁盘映像后再安装。Apple 芯片直接使用上游的 arm64 Python 包。

**回放方式**　Linux x86-64 默认用 `--mode archive` 和原始 Linux 记录逐步比对。Linux ARM64、macOS 和 Windows 默认用 `--mode native`，先核对原文件摘要，再在本机执行固定动作并保存新轨迹，最后按相同的严格判据重新回放本机轨迹。`compared_to_archive` 单列动作、观测、奖励和判决与历史记录的差异。架构变化可能影响浮点结果，自己的轨迹请在采集环境执行 `audit`。示例动作不计入策略成绩。

若要移动目录或更换架构，请在新目录重新安装并保留旧的运行记录。需要接入模型时，参见[示例配置](../link/example.json)和[接入说明](guide.md)。
