# MILLI Everyday · 日常精细操作

[English](everyday.md) · [六段仿真回放](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head) · [看双臂 PiPER 的三路机载图](https://milli-project.github.io/everyday/?lang=zh#cameras/zipper/dual_piper/head) · [逐项查看结果](https://milli-project.github.io/everyday/?lang=zh#records/zipper/panda/head) · [24 项扩展任务](everyday-extension.zh-CN.md)

镜头已经装上，锁销有没有弹出？耳机接触到了弹片，位置有没有偏？拉链看上去合拢了，底端插销还在盒内吗？这六个任务检查动作顺序、机械接触和松手后的状态。

[![仿真回放。上排从左至右为安装镜头、放回耳机、装活页，下排为补订书钉、拉合拉链、装回滤网。](media/everyday/workcells.webp)](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head)

[统一五维评测](evaluation.zh-CN.md#63-项任务的统一五维评测)纳入全部 30 项生活任务。原有 `everyday-1` 接口保留。六个新任务均接受六种本体，共 36 个任务与本体组合。原有 [33 项工业任务](tasks.md)、固定档案、评分表和历史相机输入保持原样。工业任务的[随机评测](random-layouts.zh-CN.md)默认启用全部机载相机。

本版将耳机任务更新为第二代 AirPods Pro（USB-C），评分和旧记录不可直接比较。[查看双向力曲线、CSV 模板和拟合方法](airpods-pro.zh-CN.md)。默认力学参数为仿真假设。

## 先跑一个任务

使用包含 `tools/life.py` 的[当前源码](https://github.com/milli-project/MILLI/archive/refs/heads/main.zip)或 [v1.3.0 发行包](https://github.com/milli-project/MILLI/releases/tag/v1.3.0)。v1.2.0 安装包没有这些命令。安装 [uv](https://docs.astral.sh/uv/)，解压到可写目录。在含安装脚本的目录执行。每次运行使用新的输出目录。

**Linux 或 macOS**　按[平台指南](platforms.zh-CN.md)准备编译器。

```bash
bash install.sh
bash milli life list
bash milli life demo lens runs/lens --arm piper --seed 4 --record
bash milli audit runs/lens
bash milli life replay runs/lens runs/lens.png --frame -1
bash milli life views zipper runs/eyes --arm dual_piper --seed 4
```

**Windows x64**　预览版的 `windows-x64.zip` 自带 28 个原生 DLL。直接从 Git 检出时还需要 [Visual Studio C++ 构建工具](windows.zh-CN.md)。

```powershell
.\install.cmd
.\milli.cmd life list
.\milli.cmd life demo lens runs\lens --arm piper --seed 4 --record
.\milli.cmd audit runs\lens
.\milli.cmd life replay runs\lens runs\lens.png --frame -1
.\milli.cmd life views zipper runs\eyes --arm dual_piper --seed 4
```

`runs/lens/report.json` 保存实际判决与分项测量。`runs/lens.png` 是回放末帧。`runs/eyes` 存放复位时的头部、左腕、右腕三张 PNG 和 `interface.json`。示例从待机位起步。`demo` 使用已知物体位姿、逆运动学和 50 Hz 关节目标，只用于工程验证。它默认不请求画面。`--record` 只记录所选观测类型，想保存运行过程的 RGB 请加 `--observation rgb_proprio`。

仅需物理模拟可在安装时加 `--physics-only`，跳过图像和视频命令。图像使用独立的 Blender Cycles 进程，CPU 即可运行。不同 CPU、系统和渲染版本会带来数值差异。复放请使用采集时的环境。

## 任务、成功门槛与反例

复位时物件与工装的平移、朝向等参数按各工位允许的范围采样。初始物体未抓取。参考动作有可能无法规划或装配失败。下表列关键规则，点击任务可读完整代码。持续时间是各项条件同时成立并保持的最短时长。

| 任务 | 需要验证的物理状态 | 时限 / 持续 | 可选 `--fault` |
|---|---|---|---|
| [lens](../engine/milli_living/photo.py) 相机镜头 | 双指夹起，三个卡爪正确入座，转至 47° 附近，锁销伸出超过 0.82 mm，撤手后保持静止 | 20 s / 150 ms | `misindex`、`unlocked` |
| [earbuds](../engine/milli_living/buds.py) AirPods Pro | 双耳各自入槽，径向误差 < 0.65 mm，四片弹片各受力 > 0.005 N、位移 > 0.025 mm，合盖撤手并通过[姿态与载荷检查](airpods-pro.zh-CN.md) | 22 s / 150 ms | `swapped`、`open` |
| [binder](../engine/milli_living/desk.py) 六孔活页 | 夹住长尾夹抬起分隔页，在书环打开时穿过六柱，合环后六孔仍套在柱上，夹爪撤离 | 23 s / 160 ms | `skew`、`open` |
| [stapler](../engine/milli_living/stapler.py) 订书机 | 整排钉在开盖时进入导槽，推块接触并送至前挡块，压盖偏角小于 1.2°，撤手 | 20 s / 150 ms | `edge`、`open` |
| [zipper](../engine/milli_living/zipper.py) 分离式拉链 | 先将插销送进底盒，再拉动拉头，行程至少 129 mm，18 颗活动齿全部啮合，松开后插销仍在位 | 23 s / 180 ms | `unseated` |
| [lint-filter](../engine/milli_living/laundry.py) 洗衣机绒毛滤网 | 两只底脚先挂住，压动卡扣超过 0.43 mm 并弹回，四角高度误差均小于 0.35 mm，手离开 | 20 s / 150 ms | `miss` |

```bash
bash milli life demo zipper runs/miss --arm ac --seed 4 --fault unseated
bash milli life audit runs/miss
```

`physics: true` 表示动作复放与原记录一致。这里预期 `success: false`，因为没有把插销送进底盒。反例使用正常碰撞和评分器，没有写死判决。

## 机器人与相机

| `--arm` | 仿真本体 | `joint` 指令维数 | RGB 键 |
|---|---|---:|---|
| `piper` | AgileX PiPER | 7 | `head`、`wrist` |
| `l5` | ARX L5 | 7 | `head`、`wrist` |
| `panda` | Franka Panda | 8 | `head`、`wrist` |
| `ac` | ARX AC-One | 14 | `head`、`left_wrist`、`right_wrist` |
| `dual_piper` | 两台 AgileX PiPER 共用头部支架 | 14 | 同上 |
| `tianji` | 天机 Marvin Pro M6-696 夹爪版 | 16 | 同上 |

双臂的命令按左、右排列，即使只动一臂，两路腕摄均保留。所有图像来自同一仿真时刻。每条腕摄随对应连杆运动，头部固定在机器人基座或支架。视野不会追踪物体，待机时腕摄可能看不到目标。外部机位只能在结束后的 `life replay` 使用。

[![双臂 PiPER 的机载视角。上排是待机，下排是入座时刻。在每一排中，左图为头部，中图是左腕，右图是右腕。](media/everyday/dual-piper.webp)](https://milli-project.github.io/everyday/?lang=zh#cameras/lens/dual_piper/left_wrist/operation)

**双臂 PiPER**　按列依次是头部、左腕、右腕。上排是复位时的实际观测，下排按保存的 4.78 秒仿真状态重绘。打开预览页后切换「待机」与「操作中」，就能对照同一腕摄在两个时刻的视野和遮挡。

- AC-One 采用已有的 `dual.xml` 与 `dual.json`。PiPER 使用 RoboTwin 的手腕安装位与 67° 垂直视场。Panda 在原光心加固定 −26° 支架与 64° 镜头，L5 腕摄采用原生内参的居中裁剪。
- `tianji` 仅在选中时下载[厂商夹爪版模型](https://docs.gentorobotics.ai/resources/downloads/)，校验 [SHA-256](../engine/milli_living/marvin.py) 后写入 `~/.cache/milli`。离线运行可将 `MILLI_TIANJI_ZIP` 指向同版本原始 ZIP 的绝对路径。相机中心以 CAD 外壳为参考，头部垂直视场 55°，两腕固定偏转 18°，垂直视场 77°。部分外围件惯量、相机参数和驱动增益为仿真假设。
- `env.interface().calibration["cameras"]` 给出图像宽高、`fx fy cx cy`、安装连杆及相机相对连杆的位姿。相机坐标为 X 向右、Y 向上、−Z 向前。安装参数不等于对应实机标定。

## 接入评测

```bash
bash milli life test binder runs/probe --arm panda --agent hold_policy:make --plugins examples --frames 2 --record
bash milli life audit runs/probe --with-images
bash milli python examples/everyday.py --arm dual_piper --task zipper --rgb
```

`hold_policy:make` 是两步静止检查。正式评测用自己的 `模块:工厂函数`，去掉 `--frames`。工厂接收 `env.interface()`，返回单步函数、有 `act` 方法的对象或策略与技能字典。支持动作块和 `Invoke` 分派，见[示例](../examples/hold_policy.py)。只加载可信插件。进程内 Python 接口不提供安全沙箱。

```python
from milli_sim import environment

def evaluate(make_policy, seed=None):
    with environment("life/earbuds", arm="tianji", observation="rgb_proprio",
                     command="joint", hz=20) as (case, env):
        obs, _ = env.reset(seed=seed)
        policy = make_policy(env.interface())
        while True:
            obs, reward, done, timeout, _ = env.step(policy(obs))
            if done or timeout:
                return env.report()
```

- `test` 和 `views` 省略 `--seed` 即新抽布局。`reset(seed=n)` 复现同一版本、任务、本体和种子。工程示例 `demo` 默认种子为 4。用一个进程运行一个环境，进入上下文前先解析输出路径。
- `rgb` 只给指令、时钟、曝光时间与机载图。`rgb_proprio` 再给本体状态和目标。`proprio` 不给图，`state` 另给特权几何量。种子、布局、评分和 `trace.npz` 仅供评测端使用。
- 默认 20 Hz、320 × 240、每步一次同步曝光。`--stride N` 在其余步复用最近一组图，`exposure_s` 标明曝光时间。控制频率可选 5、10、20、25、40、50、100、200、500 Hz。仿真以 2 kHz 积分，关节目标以 500 Hz 线性过渡。频率均按仿真时间计算。
- 每臂一个动作块，末项始终是**绝对夹爪开口，单位米**。`joint` 为各关节角（弧度）。`pose_base` 为世界坐标的 XYZ（米）和单位四元数 XYZW。`delta_base` 与 `delta_tool` 为相对于上个目标的位移（米）及旋转向量（弧度），分别在世界系和工具系表达。世界系 X 向前、Y 向左、Z 向上。精确界限见 `port.low` 和 `port.high`。目标越界或逆解失败会报错，两臂均不前进。
- 成功时返回奖励 1 并终止，其他步为 0，到时截断。`episode.npz` 保存动作与观测摘要，`--record` 另外保存 `observations.h5`。`audit` 重做动力学，`--with-images` 还会重绘并比较像素摘要。`trace.npz` 为回放单独保存广义位置。

## 评测后看视频

完整 `life test` 自动生成[离线播放器与视频](evaluation.zh-CN.md)。`life demo ... --videos` 可按同样结构录制参考控制器。原始文件在 `records/raw/<variant>/<episode>/`。旧记录仍可使用下方手动回放命令。

```bash
bash milli life replay runs/lens runs/lens.mp4 --width 640 --samples 12 --fps 10
bash milli life replay runs/lens runs/wrist.png --view wrist --frame 180
```

默认 `review` 从整条轨迹选一个遮挡较少的固定机位。可用 `--view` 选机载相机重绘。回放按保存的物理状态取帧，不在接触间插值。精确策略输入以 HDF5 为准。MP4 优先使用带 libx264 的 FFmpeg，缺少时用 OpenCV 的 MPEG-4 编码器，部分浏览器不支持后者。仅回放可设置 `MILLI_REPLAY_DEVICE=OPTIX` 等 Cycles 后端。`MILLI_REPLAY_DUTY` 控制帧间等待比例，无法限制瞬时 GPU 占用。

## 证据与边界

[逐项 JSON](media/everyday/evidence.json) 来自 MuJoCo 3.16.0、Linux x86-64、种子 4。36 个已知位姿参考动作中 30 个完成，其余 6 个保留原判决。AC-One 的 6 个独立反例全部被拒绝。每个组合仅一次，无法据此估计策略成功率。该次物理检查未渲染，`images_checked` 为 `false`。预览页另有 90 张独立渲染的机载首帧和 90 张操作中画面。后一组按记录的物理状态在回合结束后重绘，使用与首帧相同的机载相机和渲染流程。各组 JSON 包含相机参数和文件校验值。

```bash
bash milli python tools/check_life.py --include-tianji --examples --output runs-check.json
```

加入 `--images runs/reset` 可另查图像传感器。工程验证没有训练策略。视觉与回放共享场景、材质和物体变换。碰撞使用独立简化形状。镜头是通用卡口，耳机没有电路，活页采用分段铰接，订书钉按一整排模拟，拉链在平放约束下运动，滤网只验证安装。布料、线缝与内部纹理不能用于推断完整材料形变、耐久性或实机性能。见[资产与许可](../THIRD_PARTY.md)。
