# MILLI 视觉对照与复现

这套改动基于 `df06a2a`，保留原有仿真、观察相机和判分路径。渲染在独立的 Cycles 进程中进行。没有设置环境变量时使用原画面。以下命令从安装过 RGB 支持的仓库根目录运行，输出路径请用未占用的名字。

## 启用新版

```bash
export MILLI_VISUAL_PROFILE=realistic
bash milli render runs/network --key base/01-ac-n00 --width 800 --samples 10
bash milli life views earbuds runs/ear-views --arm ac --seed 4 --width 672 --samples 10
unset MILLI_VISUAL_PROFILE MILLI_VISUAL_SEED
```

Windows PowerShell 中用 `$env:MILLI_VISUAL_PROFILE = "realistic"`，命令前缀换成 `.\milli.cmd`。设为 `legacy` 恢复原版。Python 调用方在创建环境前设置同名变量。每个渲染进程在建场景时读取一次。

| MILLI_VISUAL_PROFILE | 用途 |
| --- | --- |
| legacy | 原渲染，默认值 |
| light | 仅改变环境反射和光源 |
| material | 在灯光基础上加入分材质的微表面、涂层和反射变化 |
| realistic | 完整效果，包括工业机器人曲面法线、工位细节、拉链织物绑定 |
| fast | 保留新版场景，减少光线反弹，放宽自适应采样阈值。建议从 4 个采样起测 |
| cinematic | 保留新版场景，提高反弹上限并收紧自适应采样阈值。建议离线回放用 32 个以上采样 |

各档仍尊重调用方指定的图像宽度和采样上限。可选的 `MILLI_VISUAL_SEED=42` 只扰动曝光、光源强度和色温。同一随机种子的照明在各机位及整个动作过程中保持一致。它独立于任务种子，默认关闭。渲染默认没有额外镜头畸变、自动曝光、时序模糊或噪声。实际相机的光学响应还需要同场实拍标定。

固定工位通过 `bash milli run` 或 `render` 启动时，非默认画面版本写入 `launch.json` 的 `runner` 后缀。随机布局和日常任务的 RGB 运行写入 `visual_profile`。复核时使用原来的配置和视觉种子。保留原评测与新版数据的区分，避免直接混合统计。策略不接收这些配置标记。

## 同状态对照

```bash
bash milli python tools/visual_survey.py runs/cells --width 480 --samples 5 --threads 4
bash milli python tools/build_visual_review.py runs/cells runs/compare.html
```

浏览器直接打开 HTML 即可。默认以 AC-One 检查 15 个工业工位和 6 个生活场景，固定工业初态和生活种子 4。程序校验返回的相机集合、每张图的摘要、尺寸和非图像观测摘要。只复核某些工位时可加 `--cells 01 15 earbuds zipper`。以下示例分开查看每一层的作用。

```bash
bash milli python tools/visual_survey.py runs/layers --cells 01 earbuds --profiles legacy light material realistic --width 800 --samples 10
bash milli python tools/build_visual_review.py runs/layers runs/layers.html
```

## 动作与近景

```bash
bash milli life demo earbuds runs/buds --arm ac --seed 4
bash milli audit runs/buds
export MILLI_VISUAL_PROFILE=realistic
bash milli life replay runs/buds runs/earbuds.mp4 --width 672 --samples 10 --fps 12 --threads 3
bash milli python tools/earbud_closeups.py runs/buds/trace.npz runs/closeups
bash milli python tools/network_trace.py runs/network.npz
bash milli python tools/network_replay.py runs/network.npz runs/rj45.mp4 --width 576 --threads 6 --fps 12 --samples 6
```

耳机近景取自第 724、147 和 608 步，只用于离线查看。耳机录像使用现有回放机位，RJ45 使用右腕相机。网络任务复用项目内的参考动作，逐步验证原记录的观测、奖励和最终判据后才输出轨迹。该条记录插入并保持成功，严格判据未通过。录像展示的是历史动作，不表示新策略成绩。

## Grus 核验记录

- 21 组 AC-One 初态，共 58 路机载画面。另有耳机 3 组与拉链 1 组离线近景。两版的初态非图像观测和相机清单一致，所有机载视图均有像素变化。
- 19 个工位使用相同的 480 × 360、5 采样、4 线程设置。包含建场景在内的首组观测耗时中位数，原版 12.49 秒，新版 13.27 秒。共享主机并行作业下的单次测量，不能代表稳定帧率。RJ45 和轴承用 800 × 600、10 采样单独检查。
- 耳机归盒 910 步、拉链 469 步、RJ45 271 步按历史动作核验。另用 PiPER、L5、Panda、双臂 PiPER 和天机抽查耳机初态，前三种额外抽查 RJ45。
- 通过固定工位、随机布局和日常任务的短程运行与复核。验证了错误的视觉种子会被拒绝。未穷举每种布局、全部机器人和全部 934 个工业配置。
- Panda 的 USB-C 与排针扩展工位均通过初态渲染检查。OptiX 离线复渲的耳机近景有轻微像素差异，三张图平均每通道绝对差均低于 0.023 个灰阶（满量程 255）。需要精确复核时请使用归档原图。
