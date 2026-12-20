# MILLI Everyday · 日常精细操作

[English](everyday.md) · [六段仿真回放](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head) · [看双臂 PiPER 的三路机载图](https://milli-project.github.io/everyday/?lang=zh#cameras/zipper/dual_piper/head) · [逐项查看结果](https://milli-project.github.io/everyday/?lang=zh#records/zipper/panda/head) · [24 项扩展任务](everyday-extension.zh-CN.md)

镜头已经装上，锁销有没有弹出？耳机接触到了弹片，位置有没有偏？拉链看上去合拢了，底端插销还在盒内吗？这六个任务检查动作顺序、机械接触和松手后的状态。

[![仿真回放。上排从左至右为安装镜头、放回耳机、装活页，下排为补订书钉、拉合拉链、装回滤网。](media/everyday/workcells.webp)](https://milli-project.github.io/everyday/?lang=zh#replay/lens/piper/head)

全部 30 项 Everyday 任务和 [33 项 Industrial 任务](tasks.md) 使用[同一套机器人接口](robot-interface.zh-CN.md)及[统一五维评测](evaluation.zh-CN.md#63-项任务的统一五维评测)。Everyday 的 13 款本体共支持 390 个任务与机器人组合。

本版将耳机任务更新为第二代 AirPods Pro（USB-C），评分和旧记录不可直接比较。[查看双向力曲线、CSV 模板和拟合方法](airpods-pro.zh-CN.md)。默认力学参数为仿真假设。

## 碰撞证据与严格成功

30 项 Everyday 任务共用逐物理步判别。环境在布局静置后开始检查，覆盖初始状态、每个 0.5 ms 积分步和控制步终点。任务条件由 `task_complete` 单独记录。只有任务完成且 `geometry.valid` 为真时，`success` 和 `strict` 才为真。违规会保留到本回合结束，继续动作可以用于诊断。

- 启用非相邻连杆与同臂相机碰撞。焊接体、相邻关节、天机同侧 Link5 与 Link7 的轴承包络和 AC 同手交错齿条不作为运动干涉。两指正常夹合允许受力，其余有效机器人内部接触的法向力大于 10⁻⁶ N 时判失败。
- 机器人参与的物理接触穿透量、可见夹指网格顶点进入有限水平支撑面的深度各自不得超过 1 mm。该值是仿真容差。工件之间的装配接触仍由各场景判定。
- `geometry.mesh` 在复位时和每条指令末端检查机器人的可见三角网格，按至少 50 Hz 记录仿真实际姿态。非相邻机器人部件发生横穿即失败，物理求解器排除的非相邻部件也在检查范围内。同一刚体、直接相邻关节和对向夹指不互查。机器人进入闭合场景部件超过 1 mm，或横穿开放曲面也判失败。场景优先使用已注册的 CAD 曲面，其余使用编译后的网格或几何体。检查范围不含纯渲染装饰和网格采样间的连续运动。
- 网格深度为零仅表示未记录到超限深度。无深度的相交见 `hits` 和 `open_crossings`。修改 PiPER 或 L5 掌部网格后，运行 `python -m tools.build_palm_guards` 重建每个手掌的七段凸包并重新执行完整性测试。
- `geometry` 保存子步总数、接触和自碰撞步数、穿透与法向力峰值、部件对、首次违规及其时刻。v2 的 `motion_safe` 要求完整证据。旧回合缺失该证据时该项为 `UNKNOWN`，需用对应版本复播，不能用历史成功标记填补。峰值法向力供诊断，不代表硬件安全认证。

夹指接触模型变更后，须在新环境重放关节命令并重新记录状态。播放器会检查模型摘要。页面中的历史截图和录制仍对应生成时的版本。

## 先跑一个任务

当前源码提供 [13 款独立 MJCF 模型](../assets/robots/)。请保留 [HDF5 参考快照](../engine/milli_robots/models/)供加载时校验。[v1.3.0 发行包](https://github.com/milli-project/MILLI/releases/tag/v1.3.0) 也支持生活任务命令，使用该版原有的机器人资产。安装 [uv](https://docs.astral.sh/uv/)，解压到可写目录。在含安装脚本的目录执行。每次运行使用新的输出目录。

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
| `ur5e` | UR5e + Robotiq 2F-85 | 7 | `head`、`wrist` |
| `widowx` | WidowX 250S | 7 | `head`、`wrist` |
| `kinova_gen3` | Kinova Gen3 + Robotiq 2F-85 | 8 | `head`、`wrist` |
| `aloha2` | ALOHA 2 | 14 | `head`、`left_wrist`、`right_wrist` |
| `dual_ur5e` | Dual UR5e + Robotiq 2F-85 | 14 | `head`、`left_wrist`、`right_wrist` |
| `yumi` | ABB YuMi IRB 14000 | 16 | `head`、`left_wrist`、`right_wrist` |
| `dual_panda` | Dual Franka Panda | 16 | `head`、`left_wrist`、`right_wrist` |

表中天机之后的七款仅接入 Everyday。接入测试验证控制接口，实际可达范围和任务完成情况取决于本体、布局和动作。ALOHA 2 输出顶部和双腕三路。三款搭载 Robotiq 的模型将夹爪连杆等效为随开度指令运动的平行滑块。详细的几何近似和相机约定见[模型说明](../engine/milli_robots/ASSETS.zh-CN.md)。

双臂的命令按左、右排列，即使只动一臂，两路腕摄均保留。所有图像来自同一仿真时刻。每条腕摄随对应连杆运动，头部固定在机器人基座或支架。视野不会追踪物体，待机时腕摄可能看不到目标。外部机位只能在结束后的 `life replay` 使用。

[![双臂 PiPER 的机载视角。上排是待机，下排是入座时刻。在每一排中，左图为头部，中图是左腕，右图是右腕。](media/everyday/dual-piper.webp)](https://milli-project.github.io/everyday/?lang=zh#cameras/lens/dual_piper/left_wrist/operation)

**双臂 PiPER**　按列依次是头部、左腕、右腕。上排是复位时的实际观测，下排按保存的 4.78 秒仿真状态重绘。打开预览页后切换「待机」与「操作中」，就能对照同一腕摄在两个时刻的视野和遮挡。

- 每款 MJCF 模型都包含相机外壳和对应的碰撞体。AC-One 两腕安装 D405。单臂和双臂 PiPER 均采用 RoboTwin 的腕部安装位，垂直视场为 67°。Panda 使用固定 −26° 支架，垂直视场为 64°。L5 腕部画面按原生内参居中裁剪。
- [天机模型](../assets/robots/tianji/)随源码提供，安装后可离线运行。相机中心以 CAD 外壳为参考，头部垂直视场 55°，两腕相机的光轴固定偏转 18°，垂直视场 77°。部分外围件惯量、相机参数和驱动增益为仿真假设。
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
- 每臂动作的最后一项是绝对夹爪开口，单位为米。关节角用弧度。绝对位姿使用对应机械臂的固定基座系，四元数按 xyzw 排列。增量指令相对于上一目标，分别使用基座轴或工具轴。越界或非法输入抛出 ValueError，合法但不可达的目标会以 unreachable_pose 结束本轮，两臂均不前进。
- 成功时返回奖励 1 并终止，其他步为 0，到时截断。`episode.npz` 保存动作与观测摘要，`--record` 另外保存 `observations.h5`。`audit` 重做动力学，`--with-images` 还会重绘并比较像素摘要。`trace.npz` 为回放单独保存广义位置。

## 评测后看视频

完整 `life test` 自动生成[离线播放器与视频](evaluation.zh-CN.md)。`life demo ... --videos` 可按同样结构录制参考控制器。原始文件在 `records/raw/<variant>/<episode>/`。旧记录仍可使用下方手动回放命令。

```bash
bash milli life replay runs/lens runs/lens.mp4 --width 640 --samples 12 --fps 10
bash milli life replay runs/lens runs/wrist.png --view wrist --frame 180
```

默认 `review` 从整条轨迹选一个遮挡较少的固定机位。可用 `--view` 选机载相机重绘。回放按保存的物理状态取帧，不在接触间插值。精确策略输入以 HDF5 为准。MP4 优先使用带 libx264 的 FFmpeg，缺少时用 OpenCV 的 MPEG-4 编码器，部分浏览器不支持后者。仅回放可设置 `MILLI_REPLAY_DEVICE=OPTIX` 等 Cycles 后端。`MILLI_REPLAY_DUTY` 控制帧间等待比例，无法限制瞬时 GPU 占用。

## 证据与边界

[历史试验记录](media/everyday/evidence.json)来自 MuJoCo 3.16.0、Linux x86-64、种子 4。36 个已知位姿参考动作中 30 个完成，其余 6 个保留原判决。AC-One 的 6 个独立反例全部被拒绝。每个组合仅一次，无法据此估计策略成功率。该次物理检查未渲染，`images_checked` 为 `false`。预览页另有 90 张独立渲染的机载首帧和 90 张操作中画面。后一组按记录的物理状态在回合结束后重绘，使用与首帧相同的机载相机和渲染流程。各组 JSON 包含相机参数和文件校验值。

```bash
bash milli python tools/check_life.py --examples --output runs-check.json
```

加入 `--images runs/reset` 可另查图像传感器。工程验证没有训练策略。视觉与回放共享场景、材质和物体变换。碰撞使用独立简化形状。镜头是通用卡口，耳机没有电路，活页采用分段铰接，订书钉按一整排模拟，拉链在平放约束下运动，滤网只验证安装。布料、线缝与内部纹理不能用于推断完整材料形变、耐久性或实机性能。见[资产与许可](../THIRD_PARTY.md)。
