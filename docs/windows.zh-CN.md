# Windows x64 原生运行指南

[English](windows.md) · [中文首页](../README.zh-CN.md) · [任务清单](tasks.md)

## 选择下载包

| 下载方式 | 需要准备 |
| --- | --- |
| [Windows x64 发行包](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-windows-x64.zip) | 推荐使用 [uv](https://docs.astral.sh/uv/)。包内有源码、资产、28 个已编译的动态库及摘要清单。 |
| [源码包](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-source.zip) 或 Git 克隆 | 另需 Visual Studio 2022 的“使用 C++ 的桌面开发”、x64 MSVC 和 Windows SDK。只装对应的 Build Tools 也可以。 |

已在中文版 Windows 11 x64 验证。直接使用 Windows 发行包无需 WSL、Bash、Visual Studio 或 GPU。建议为解释器、依赖、缓存和运行结果留出数 GB 空间。软件发行版为 v1.3.0，沿用 MILLI v1.0 的任务表、指令修订和 `milli-1.0.0` 计分协议。

## 第一次安装

1. 如果还没有 uv，在终端运行 `winget install --id astral-sh.uv -e`，然后打开**新终端**，用 `uv --version` 确认安装。也可以使用带 `py` 启动器、pip 和 venv 的 64 位 Python 3.10 与 3.11。前者运行仿真，后者运行机载相机。
2. 在下载目录执行 `Get-FileHash .\MILLI-v1.3.0-windows-x64.zip -Algorithm SHA256`，与[发行包摘要](https://github.com/milli-project/MILLI/releases/download/v1.3.0/MILLI-v1.3.0-SHA256SUMS.txt)对照。GitHub 自动生成的 Source code 压缩包需要本机编译。
3. 将 Windows 包完整解压到较短、可写的新目录。在能看到 `install.cmd` 的文件夹打开 PowerShell，依次执行下面的命令。

```powershell
.\install.cmd
.\milli.cmd demo runs\first
.\milli.cmd render runs\usb
.\milli.cmd record-info runs\usb
```

首次安装会下载缺少的 Python 解释器与依赖包。安装器核对文件摘要、MuJoCo 接口和 28 个动态库，随后检查任务表、物理执行、采集与回放。保持网线不动两步，预期得到 `strict: false` 和 `Physics and capture OK`。安装完成后可离线运行。只需物理和计分时执行 `.\install.cmd --physics-only`，稍后再运行完整安装即可补齐相机。

## 怎么看结果

- **检具提起。** 默认示例从料架提起桥板，共 1,963 步。打开 `runs\first\verdict.json` 查看 `observed_checks` 和 `strict`。本次 Windows 验收的 11 项判据都通过。
- **网线反例。** 运行 `.\milli.cmd demo runs\rj45 --number 1`。示例中插头留在端口内，终局奖励为 1，推进过程中一侧手指失去有效夹持，`failed` 中会出现 `control`。应以 `strict` 为判决依据。
- **相机。** 打开 `runs\usb\frames\` 查看从 `observations.h5` 导出的 AC-One 头部、左腕和右腕图像。这里用一次保持动作检查相机。每次运行都要用新的输出目录。

Windows 默认模式先检查 Linux 历史记录的文件摘要，再从相同初态种子执行记录中的固定动作，保存本机的 `episode.npz`，用原始严格校验程序重新执行并核对每一步。顶层判决来自本机运行。字段 `replay` 记录本机回放校验，`compared_to_archive` 单独比较历史记录与本机的动作、奖励、判据和观测哈希。不同 CPU、编译器或数值库可能带来末位差异，接触过程甚至最终判决也可能发生变化。程序保留实际差异。示例不计入策略成绩。

所有受支持的平台均可通过 `--mode archive` 强制核验原始 Linux 记录，也可通过 `--mode native` 生成并严格核对本机轨迹。Linux x86-64 默认使用前者，Linux ARM64、macOS 和 Windows 默认使用后者。对自行采集的记录，`audit` 始终执行原来的严格校验，建议在采集环境中运行。

## 接入控制器或模型

批量评测见[评测与视频导出](evaluation.zh-CN.md)。在当前源码下运行 `.\milli.cmd eval --plan examples\eval.json --out runs\check`，打开 `runs\check\report.html`。

```powershell
.\milli.cmd tasks
.\milli.cmd cases --number 2 --arm piper
.\milli.cmd python examples\environment.py
.\milli.cmd run base/31-ac-n00 runs\probe --agent hold_policy:routed --plugins examples --frames 3 --record
.\milli.cmd audit runs\probe
.\milli.cmd python link\check_link.py runner --workcell engine
```

用例编号中的斜杠保持为 `/`。下例用独立 Python 进程接收 PiPER 的头部、腕部图像和本体状态，示范模型保持当前位置。请只运行自己信任的模型代码。

```powershell
$env:MILLI_POLICY_CONFIG = (Resolve-Path .\link\example.json).Path
.\milli.cmd run usb_c/common/00/piper runs\link --agent milli_link:make --observation rgb_proprio --hz 50 --frames 2 --stride 2 --record
.\milli.cmd frames runs\link
Remove-Item Env:MILLI_POLICY_CONFIG
```

## 计分示例

下列命令预先登记 4 个用例，只执行其中 1 个的完整预算。静止策略无法提起桥板，预期得到失败 1 例、缺失 3 例。用 CMD 重定向审计凭据，可以避免旧版 PowerShell 把 JSON 改为 UTF-16。

```powershell
.\milli.cmd score plan dev runs\plan --task 31 --arm ac --observation proprio
.\milli.cmd run base/31-ac-n00 runs\entries\first --agent hold_policy:make --plugins examples --label hold-v1 --raw-only --record
cmd.exe /d /c ".\milli.cmd audit runs\entries\first > runs\entries\first\audit.json"
.\milli.cmd score report runs\plan runs\entries runs\scores --require-receipts
```

## 常见问题

- 找不到启动命令时，确认终端工作目录包含 `install.cmd` 和 `milli.cmd`。无需更改 PowerShell 执行策略或手动激活环境。
- 安装失败时检查 Python 软件源与 GitHub 连接，再次运行原安装命令。使用 uv 时可通过 `UV_DEFAULT_INDEX` 指定平时信任的软件源。
- 动态库、编译源文件或 MuJoCo 摘要不符时，重新解压已核验的发行包。自行修改源码后先关闭占用 DLL 的程序，在具备 C++ 工具的终端执行 `.\install.cmd --rebuild`。更换电脑或目录时应在新目录重新安装。
- `.\milli.cmd check-tasks` 检查 33 项任务和 4 个额外配置。每项只重置、执行一步、读取判决，不能据此推断任务成功率。
