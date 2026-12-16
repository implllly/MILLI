# AirPods Pro 归盒与接触标定

[English](airpods-pro.md) · [回放与同步受力曲线](https://milli-project.github.io/everyday/?lang=zh#replay/earbuds/tianji/head) · [六种本体的机载相机](https://milli-project.github.io/everyday/?lang=zh#cameras/earbuds/ac/right_wrist/operation) · [默认参数](media/everyday/airpods-profile.json)

**当前没有实物测力数据。** `life/earbuds` 模拟第二代 AirPods Pro 与 USB‑C 充电盒的机械接触。默认参数标记为 `unmeasured-prior`。可从测力记录辨识吸入、拔出和开合盖阻力。仿真无法证明实物手感一致，也不检查是否真的通电充电。

[![AC-One 仿真特写。左起为抓取、双耳到位、合盖撤手。](media/everyday/airpods.webp)](https://milli-project.github.io/everyday/?lang=zh#replay/earbuds/tianji/head)

## 第一次跑

按[安装说明](everyday.zh-CN.md)装好预览版后，在仓库根目录运行。每条写文件的命令都使用新目录。Windows PowerShell 把 `bash milli` 换为 `.\milli.cmd`。

```bash
bash milli life contact runs/gauge
bash milli life demo earbuds runs/dock --arm ac --seed 4
bash milli audit runs/dock
bash milli life replay runs/dock runs/dock.mp4 --width 1024 --samples 20 --fps 25
```

第一条命令生成 `simulation.svg`、`simulated.csv`、`template.csv`、`profile.json` 和 `report.json`。第二条让机器人从待机位出发，依次抓取两个自由物体、移至槽口上方松手，最后沿弧线推盖。第三条用保存的动作重新积分并逐点比对状态、判决和载荷。只有最后一条需要渲染回放。

`demo` 使用物体位姿、夹指几何和逆运动学，输出 50 Hz 关节指令。单臂依次操作两耳，双臂按左右分工。没有动作阶段能把耳机直接吸附到目标位姿。评测自己的策略时请使用 [`life test`](everyday.zh-CN.md#接入评测)，不指定种子时会随机摆放。双臂三路机载图和单臂两路机载图都保留遮挡。外部机位只用于回放。

## 物理模型与边界

| 项目 | 实现和依据 |
| --- | --- |
| 外形和质量 | [Apple 技术规格](https://support.apple.com/en-us/111834)给出每只 5.3 g，长宽深 30.9、21.8、24.0 mm，空盒 50.8 g。盒体建模采用[外形图](https://developer.apple.com/download/files/accessories/dimensional-drawings/magsafe-charging-case-usb-c-for-airpods-pro-2nd-generation.pdf)的 60.62 mm 宽、45.21 mm 高和标称 115° 开角。 |
| 内部结构 | 参考[拆解照片](https://www.52audio.com/archives/176691.html)。耳柄末端金属接触区、每槽两片独立的侧向弹片、硅胶耳塞和盖内凹腔均有几何。外形为程序重建，槽形、惯量分布、接触材料和内部尺寸为估计。 |
| 磁吸 | [力模型](../engine/milli_living/buds_load.py)用同一势能计算轴向吸力和横向纠偏，两只耳机均可受两个槽的磁场作用。力与反作用力作用于同一个世界坐标点。初始轴向表在 0 mm 处为 0.405 N，12 mm 处衰减至零。它仅代表模型中的磁力。 |
| 柔顺和铰链 | 耳塞沿声嘴方向压缩。盒盖有角度相关的力矩、方向相关的耗散和黏性阻尼。桌面支座通过六自由度弹性连接夹持盒体，左右耳起始时放在带孔托座上。没有模拟手指皮肤、硅胶连续体、磁场有限元或听觉反馈。 |

观测、碰撞和标定共用[截面尺寸](../engine/milli_living/buds_shape.py)。碰撞槽由分段凸面围成，保留中空通道。几何和质量约束只覆盖部分物理特性。想调整夹具、弹片、摩擦、耳塞或转轴阻尼，可从默认 JSON 复制一份修改，各参数范围见 [`LIMITS`](../engine/milli_living/buds_load.py)。不同参数组须分开比较。

## 用实物测力

![标定台仿真曲线。上排为完整位移和角度范围，下排为局部放大。](media/everyday/airpods-forces.webp)

[虚拟标定台](../engine/milli_living/buds_bench.py)固定盒体，规定运动轴线和速度，其他柔顺部件参与接触求解。机器人评测中没有这些导轨。下列步骤让实物曲线与标定台的受力定义一致。

1. 固定盒体并保持竖直。调零测量夹具，耳机自重保留在读数里。双耳沿各自槽轴竖直运动。完全入座的位置记为 0 mm。测耳机时保持盖子全开，测盖子时取出双耳。闭合位置记为 0°。
2. 沿同一路径做成对的匀速往返。**拔出为正，开盖为正**，反向行程保持同一个符号约定。回程中为抵消吸力而向上拉住耳机，读数仍可为正。若用力计测盖子，换算为铰链轴上的有符号力矩，使用随位置变化的垂直力臂。1 N × 1 mm = 1 mN·m。
3. 复制 [CSV 模板](https://milli-project.github.io/everyday/contact/template.csv)，以一个真实试次编号替换 `replace-me`，实测来源为 `instrument`。可只保留一个部件的往返两段。删除没测的整组行，不能用零填补。换速度或复测时另存新文件并换试次编号。
4. 排除换向、起停和顶住硬限位的采样。模板中给出了建议的采样位置。力量和力矩必须带符号，速度填正的大小。位置按采集顺序严格单调，反向时递减。同一份 CSV 每类测量只用一个速度。

| `part` | `direction` | 填入的三列 | 建议覆盖 |
| --- | --- | --- | --- |
| `L` 或 `R` | `pull`、`insert` | `speed_mm_s`、`gap_mm`、`gauge_N` | 0.06–12 mm，默认 10 mm/s，支持 2–50 mm/s |
| `lid` | `open`、`close` | `speed_deg_s`、`angle_deg`、`gauge_mNm` | 0.5–114.5°，默认 60°/s，支持 10–180°/s |

未用的三个数值列留空。耳机在首毫米内的采样间距建议不超过 0.08 mm，之后不超过 0.4 mm，盒盖不超过 2°。端点之间的曲线使用分段线性插值。0 mm 和 0° 处的值由邻近测点外推。不要把它们解释为直接测得的脱扣峰值。

```bash
bash milli life contact runs/identified --fit run-A.csv --validate run-B.csv
bash milli life demo earbuds runs/identified-dock --arm ac --seed 4 --contact-profile runs/identified/profile.json
bash milli audit runs/identified-dock
```

只有第一次测量时可省略 `--validate`。后续使用 `life contact 新目录 --profile 旧目录/profile.json --fit 第二个部件.csv` 增量更新。仅验证时保留 `--profile` 和 `--validate`。调整 `--mm-s` 与 `--deg-s` 可改变输出的仿真扫速，拟合与复测始终使用 CSV 内记录的速度。

程序先从测力值中扣除仿真的重力、弹片接触、既有黏性阻尼等贡献，再联合拟合往返两段的保守力和耗散。吸力随间隙单调衰减，耗散受非负约束。未测部件保留输入参数。单速曲线无法唯一确定摩擦、磁力和阻尼的物理来源，拟合得到的是规定路径上的等效阻力。轴外误差、斜拔、软材料接触、磨损和不同速度的手感仍需单独验证。

检查 `report.json` 中的 `training_before`、`training_after` 与 `validation`。每一方向都给出平均绝对误差、均方根误差、峰值差和功差，后两者按仿真减输入计算。观察 `validation.svg` 中实测点和模型曲线是否吻合。程序会拒绝相同试次或改名后数值相同的同部件往返数据。它无法确认仪器来源或试次是否真正独立。合成输入一律标记为 `synthetic`，拟合参数为 `synthetic-fit`。

## 任务判定和记录

- 每只耳机都要被同一夹爪的两个指垫同时接触至少 8 ms，并相对起点抬升超过 8 mm。
- 相对各自槽位，径向误差 < 0.65 mm，高度误差绝对值 < 0.24 mm，倾角 < 4°，偏航误差绝对值 < 12°。四片弹片需分别压缩超过 0.025 mm，与对应金属区的法向接触力均超过 0.005 N。
- 盖角绝对值 < 1.5°，角速度绝对值 < 0.04 rad/s。指垫离开耳机和盒盖，所有夹爪中心距盒体原点超过 85 mm。所有条件需连续保持 150 ms。
- 从第一条动作开始，每个物理步检查[载荷与行程限制](../engine/milli_living/buds_load.py)。夹指法向力之和达到 56 N、机器人直接压盒达到 20 N、推盖力矩绝对值达到 90 mN·m、支座单轴平移达到 2 mm 或转角达到 0.074 rad，都会使本回合失去通过资格。这些是基准的防蛮力规则，不能当作产品损坏阈值。

`forces.npz` 保存 2 kHz、50 列的评测侧记录。每行包含物理步起始时刻和该步求解后的接触载荷。机器人作用力分量沿盒体局部轴，触点列为正的法向力。`lid_robot_mNm` 是夹爪施加的铰链力矩，关盖方向为负。交互图每 20 ms 取绝对值最大的带符号采样，角度取区间起点。视频为 25 fps，查亚帧峰值请读原始数据。图中弹片值取同一时刻两触点中较小的一个，再按时间窗取峰值。

```python
import numpy as np

with np.load("runs/dock/forces.npz", allow_pickle=False) as f:
    x = f["samples"]
    columns = list(f["columns"])
    torque = x[:, columns.index("lid_robot_mNm")]
    i = np.argmax(abs(torque))
    print(x[i, 0], torque[i])  # s, mN·m
```

同一参数也可通过 Python 的 `milli_sim.environment("life/earbuds", arm="ac", contact_profile=参数字典)` 传入。参数与机械模型的摘要写入布局和轨迹。`env.contact_trace()` 仅供评测侧读取，不在 RGB 策略输入中。旧耳机记录请用 [rc.1](https://github.com/milli-project/MILLI/tree/v1.3.0-rc.1) 重放，新任务修订号为 `ap2-usbc-1`。

[六种本体的记录](media/everyday/evidence.json)均为种子 4 的单次已知位姿参考动作。[补充记录](media/everyday/airpods-checks.json)包括开盖反例和 AC-One 的种子 51。另可用 `--fault swapped` 复现左右放反，或 `--fault open` 复现双耳入座后未合盖。用 `bash milli python tools/check_contact.py` 可复核磁力方向、数据拒绝逻辑、换速度合成复测和观测隔离。
