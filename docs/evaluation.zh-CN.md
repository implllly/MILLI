# 评测与视频导出

[English](evaluation.md) · [随机布局](random-layouts.zh-CN.md) · [示例计划](../examples/eval.json)

从当前源码运行。升级后重新执行 `bash install.sh`，安装视频依赖 PyAV。Windows 用 `.\install.cmd` 安装，下文的 `bash milli` 换成 `.\milli.cmd`。每次评测使用新目录。

```bash
bash milli eval --plan examples/eval.json --out runs/check --video-width 640 --video-samples 2
bash milli verify-export runs/check
```

直接打开 **`runs/check/report.html`**。示例在三个工位各保持原姿态四个控制步，仅 RJ45 请求 RGB。这是接口短测，不能用于正式排名。

```text
runs/check/
  report.html        离线播放器与回合列表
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

请完整保留目录。只分享播放效果时，可复制 `report.html` 和它旁边的 `videos/`。`records/` 包含仿真内部状态、日志和物体真值，请与被测策略隔离。只加载可信的计划、插件、录像与编译模型。

## 运行策略

完整的 `run`、`test` 和 `life test` 自动导出上述结构。单次 `--frames` 短测及 `life demo` 默认保留原来的轻量输出，加 `--videos` 开启视频。单次运行可用 `--raw-only --record` 生成旧版平铺目录及 HDF5。批量 `eval` 总是导出视频。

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

工业任务的 `run`、`test` 支持 `--render-threads N`，范围 1～64，默认 1。下例保持原有采样率和曝光时刻，让每台相机使用 4 个 Cycles 线程。固定测试集正式计分仍要求 1 线程。多线程适合性能测试和自定义评测。

```bash
bash milli run base/01-ac-n00 runs/cpu4 --agent hold --frames 24 --record --observation rgb_proprio --hz 20 --width 320 --samples 4 --stride 4 --render-threads 4
bash milli audit runs/cpu4
```

自定义评测计划可在工业任务的 `defaults` 或单条配置填写 `"render_threads": 4`。Python 接口使用 `milli_sim.environment(..., render_threads=4)`。检查 `launch.json` 的 `options.render_threads`。独立接入的策略脚本需要向环境传入此参数。生活任务沿用 `--threads`，全局回看沿用 `--video-threads`。

在 Linux ARM64 上，启动器在启动 Blender 之前先绑定相机进程并将线程数传给 Blender。默认在进程获准使用的 CPU 中依次检查核心容量、最高频率和 Cortex-X925/A725 标识，优先放在性能核上。性能核不足时继续使用其余可用核。无法区分核心时，各核按进程号轮换。不会解除容器或作业限制，也不改变策略进程和物理仿真的亲和性。

- `MILLI_RENDER_AFFINITY=auto` 默认只在 ARM64 优先性能核。工业任务在 x86 上沿用原有轮换方式。`performance` 在其他 Linux 主机也尝试优先高性能核。`legacy` 恢复按进程号轮换。`inherit` 完全沿用上级 CPU 掩码。
- `MILLI_RENDER_CPUS` 可指定精确的逻辑 CPU 列表，例如 `5-8`。先确认本机拓扑及允许的 CPU。该设置优先于自动选核，不能与 `inherit` 同用。掩码与线程数独立，多进程时宜使用互不重叠的核。

在目标设备上复测，按顺序和逆序各跑一轮。把 `--task 1` 换为 `--task 2` 可测 USB-C。可选 `--cpus` 接受有序且逗号分隔的 CPU 编号，取前 N 个给 N 线程测试，每个物理核建议只选一个编号。

```bash
bash milli python tools/test_render_cpu.py
bash milli python tools/bench_render_cpu.py runs/thread-test --task 1 --repeat 2
```

每轮诊断使用固定布局、保持动作、三路相机、7 组曝光。输出 `comparison.json` 包含实际 CPU、各帧计时、首组与后六组均值、整条用时和逐张 RGB 摘要。程序直接比较 HDF5 中的像素、动作及观测摘要和判定。对照不一致时保留数据并以失败状态退出。跨设备和跨 Blender 版本请各自验证。

## 视频对应哪一刻

- **输入视频**来自实际送达策略或子技能的 RGB 帧。默认送达全部可用机载视角，可用 `--input-cameras head,left_wrist` 限定。策略对象或函数可定义 `milli_cameras(tick, available)`，逐次返回所需相机名序列。模型内部自行丢弃的画面无法从接口推断，请在这里声明。纯本体感知没有输入视频。`observations.h5` 仍可能保留其他机载传感器的原图。
- **全局视频**使用独立固定机位，只供回看。评测在复位及每个控制步后保存 MuJoCo 积分状态，并记录编译模型和变化的几何尺寸。渲染在独立副本上恢复原状态，校验状态字节、各刚体位姿和几何尺寸。期间不重放动作、不推进物理、不插值位姿。时间轴保留控制步、仿真时刻和请求对应的图像索引。视频覆盖 `[0,T)`，终态单存 PNG。零时长回合仅显示一帧，仿真时长仍为零。MP4 有损压缩，逐像素检查请读取原始 HDF5。
- `--video-renderer auto` 在有场景描述时使用 Cycles，其余使用 MuJoCo。快速预览选 `mujoco`，要求 Cycles 则选 `cycles`。默认 `--video-width 1280 --video-fps 25 --video-samples 4 --video-threads 2`，宽度须为 16 的倍数。每个采样时刻取当时或之前最近的已记录状态，保留原始时间戳。视频参数仅影响回看，不改变模型观测。

## 校验、修复与导入

```bash
bash milli verify-export runs/check
bash milli export --resume runs/check --only missing-media
bash milli export --resume runs/check --only report
bash milli export --source native=runs/old --out runs/imported --input-cameras head,left_wrist
bash milli verify-export runs/imported --allow-incomplete
```

`verify-export` 检查原始证据、解码后的视频、时间轴和索引。另用 `audit` 进行单回合物理复算。修复沿用原始配置和已核验记录，不调用策略、不补造分数。更换配置需另起评测。任务失败也能产生完整记录。批量导出不完整时返回退出码 2。对应组缺少判决时，严格成功率为空，覆盖情况及上下界见 `summary.json`。

可重复传入 `--source 名称=目录` 对比多组旧评测。导入会复制记录，保留源目录。仅在确知旧策略使用的相机时声明输入。只有动作轨迹的旧数据无法生成可校验的全景。缺少状态或图像时会标明缺项。`--allow-incomplete` 接受已声明的缺项，仍校验现有证据。
