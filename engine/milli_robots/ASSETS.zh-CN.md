# 13 款机器人与相机组件

MILLI 从[独立 MJCF 资产库](../../assets/robots/)读取机身、机位、支架和碰撞几何。内置本体的 `models/<id>/robot.h5` 是校验所需的参考快照。工位可以调整基座位置、停用一条机械臂或为夹具配置自己的接触规则。

[查看原有六款机器人的相机与碰撞体图册](../../docs/robot-cameras.pdf) · [机器人接入说明](DEVELOPING.zh-CN.md)

这 13 款本体均已注册到 30 个 Everyday 任务。Industrial 仍使用原有 45 组已标定的工位和本体。更换机器人后请按新本体重新生成评测计划。接入测试覆盖初始化和控制接口，实际任务的可达性与完成情况取决于机械臂、夹爪和动作序列。

## 运行和检查

在仓库根目录使用已安装 MILLI 依赖的 Python 环境。第一条命令检查版本和文件摘要，第二条命令将 13 款本体与各自的快照比对，并检查相机碰撞体和夹爪间隙。第三条命令渲染指定机型的整机、碰撞体和各机位画面，需要可用的 OpenGL 环境。

```shell
python runner/milli.py verify --engine
python -m tools.check_robot_assets --check --report checks.json
python -m tools.check_robot_assets ac panda --render views
```

下面的例子将 Panda 安装到日常任务中。工业任务使用同一接口，例如把任务名换成 `rj45`。

```python
import milli_sim

with milli_sim.environment(task_id="lens", robot="panda", observation="proprio",
                           command="joint", horizon=1) as (_, env):
    obs, info = env.reset(seed=42)
    print(env.interface().mounted_sides)
```

每款本体在 `assets/robots/<id>/` 下都有独立的 `model.xml`、`asset.json` 和 `meshes/`。加载器先校验 HDF5 快照的格式、机型、相机清单和内嵌网格引用，再从 MJCF 创建模型树，从 `asset.json` 读取关节链和机位。修改模型后请重启进程，重新生成绑定本体摘要的评测计划。

可在 MuJoCo 3.16.0 环境中调用 `tools.check_robot_assets.read(Path("engine/milli_robots/models/panda/robot.h5"))` 查看单独编译的快照。快照保留制作时的驱动配置，实际任务使用当前引擎的驱动限制和夹爪约束。

## 原有六款的文件与机位

| 机型 ID | 总览与腕部 | 组件与近似 |
| --- | --- | --- |
| [ac](../../assets/robots/ac/) | head、left_wrist、right_wrist | D405 腕机、ARX 连接件、两块按各自高清腕壳拟合的垫块。中央支架槽中装有简化外壳 |
| [panda](../../assets/robots/panda/) | head、wrist | D435、降至 13.40 mm 的平台、26° 楔块。螺柱与掌侧孔位约有 1 mm 偏心，装配前需复核 |
| [piper](../../assets/robots/piper/) | head、wrist | D435 和 RoboTwin 腕座。机身使用定向盒，支架使用凸包 |
| [dual_piper](../../assets/robots/dual_piper/) | head、left_wrist、right_wrist | 两套 PiPER 腕机，各自跟随所在的第六连杆。中央立柱上装总览相机 |
| [l5](../../assets/robots/l5/) | head、wrist | 使用原有 camera 网格。将原来简化的胶囊改为相机及连接臂的统一凸包 |
| [tianji](../../assets/robots/tianji/) | head、left_wrist、right_wrist | 保留 Marvin Pro 的两台腕机和头部深度相机。为头部网格补碰撞体。两侧单目外壳也有碰撞网格，未新增观测通道 |

## 新增七款的装配说明

| 机器人与 ID | 机械臂 | 实体相机、支架与碰撞几何 |
| --- | --- | --- |
| [UR5e](../../assets/robots/ur5e/) | 6 轴 | 主视立柱，腕部 D435 和 26° 转接座，夹爪为 Robotiq 2F-85 |
| [WidowX 250S](../../assets/robots/widowx/) | 6 轴 | 头部和腕部均使用 D405 外壳网格。支架、夹指内垫和机位由 MILLI 设计 |
| [Kinova Gen3](../../assets/robots/kinova_gen3/) | 7 轴 | 固定主视立柱。腕机嵌入视觉腕壳，保留原生安装面、镜窗和光轴，腕部碰撞体覆盖一体式组件 |
| [ALOHA 2](../../assets/robots/aloha2/) | 双 6 轴 | 顶部和双腕 D405。保留 938 mm 基座间距、原始相对机位和横梁。底板架空 34 mm，整机相对原始布置上移 22 mm，给线缆和设备边沿留出空间。省去低位相机和原厂桌面 |
| [Dual UR5e](../../assets/robots/dual_ur5e/) | 双 6 轴 | 两套 UR5e、2F-85 和 D435 腕座共用中央主视支架。两基座相距 530 mm |
| [ABB YuMi IRB 14000](../../assets/robots/yumi/) | 双 7 轴 | 共用躯干，顶部横梁和双腕支架均带独立外壳与碰撞盒。夹爪最大开度 50 mm |
| [Dual Panda](../../assets/robots/dual_panda/) | 双 7 轴 | 两臂共用同一组 Panda 网格和中央主视立柱。两基座相距 580 mm，独立腕机沿用单臂 D435 与楔块 |

单臂输出 `head` 和 `wrist`，双臂输出 `head`、`left_wrist` 和 `right_wrist`。腕机随各自末端固定运动。UR5e、Dual UR5e 和 Gen3 保留 Robotiq 2F-85 夹持垫和连杆网格。为适配双滑指接口，两指沿对称滑轨运动，开度范围为 0–85 mm。四杆机构的外观固定在 54 mm 中间开度，未模拟被动物体包络和自适应传动。相机支架、接触代理与安装外参用于仿真，未经实机校准。

## 安装参考

PiPER、双臂 PiPER、Panda 和 L5 的总览相机、立柱和横梁以 MILLI 场景为依据。相机外壳按 90 × 31 × 24 mm 近似。AC-One 头部采用适配槽口的 31.8 × 13.9 × 16.9 mm 仿真件，不能按完整 D405 尺寸使用。AC-One 两腕支架与高清腕壳的采样间隙分别为 3.17–5.76 mm 和 2.85–5.41 mm。垫块在固定接合面预留 0.1 mm 嵌入量，未建模紧固件和线缆。

## HDF5 参考快照与碰撞检查

- `/model` 为 MuJoCo 3.16.0 编译模型，`/state[0]` 为待机状态，根属性 `mask` 指定状态字段。记录没有任务轨迹或评测签名。
- `/source/model.xml` 和 `/source/assets/*` 保存制作快照时的 MJCF 和网格。修改任务使用的模型，请编辑 `assets/robots/<id>/`。更新参考快照时，需同步更新内嵌源文件、编译模型、索引、状态和校验值。
- `/cameras/<机位>` 含挂载父体、父体坐标系下的位置和四元数、垂直视场角、640 × 480 的内参，以及 `visual_geoms` 和 `collision_geoms` 两张名称表。可用 `m.geom(name).id` 查找。长度以米计，四元数按 w、x、y、z 排列。物理相机和仿真内参可能不同。
- 外观使用第 2 组，碰撞使用第 3 组。通用装配的相机组件 contype / conaffinity 分别为左腕 16 / 47、右腕 32 / 31、固定相机 1 / 62。继承 MILLI 同臂碰撞过滤，新增部件不改变本体质量和惯量。若要验证同臂手指和支架的间隙，使用显式距离查询，与接触事件分开判断。
- `/arms` 记录各臂的手指连杆、关节与开度映射。`/provenance` 保存来源和相关许可信息。请在再分发前核实网格授权范围。
- `checks.json` 记录模型摘要、碰撞体名称和开度扫描结果。13 款本体共有 33 路相机，`contact_and_release` 合计覆盖 147 个相机碰撞体。`additional_checked` 另列 31 个碰撞体，包括单臂及双臂 PiPER 的底座垫块、天机两侧的头部外壳和 YuMi 的机身部件。半径 2 mm 的探针在每个碰撞体上选一个表面点检查接触和分离，无法验证整个外形。
- 以不超过 1 mm 的开度间隔扫描 20 只手腕。分机型的最小间隙及对应开度见检查报告的 `clearance` 字段。该结果只针对建模的碰撞体，无法推断实机安全距离。执行具体操作前仍需检查工件、桌沿、其他连杆、另一只手臂及线缆相对整个轨迹的间隙。

## 来源与许可

新增机型的原始描述与网格来自 [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/c78175e250ba36b0c131b8886bdce64eb77bb22a) 和 [Örebro University 的 YuMi 描述包](https://github.com/OrebroUniversity/yumi/tree/fb7f57df05444e6a28df6eda26034de730b8f8fe/yumi_description)。Dual Panda 沿用下文的 Panda 资源。

各上游模型沿用各自的许可条件，见[第三方来源说明](../../THIRD_PARTY.md)和文件内的 `/provenance`。本目录直接提供获准公开分发的 Marvin Pro 仿真快照。`models/tianji/robot.h5` 保留制作时的来源记录，原始网格的后续使用和再分发请遵守厂商条款。

- [RealSense D405 网格和坐标](https://github.com/realsenseai/realsense-ros/blob/960306819f45006ca3f903aa046bed32c509679a/realsense2_description/urdf/_d405.urdf.xacro) 与 [ARX D405 连接件](https://github.com/ARXroboticsX/ARX_Model/blob/a45e8dbb4b1844ae7aef62d16182e5f1724da6d3/standard/d405%E7%9B%B8%E6%9C%BA%E8%BF%9E%E6%8E%A5.STL)。
- [RoboTwin 对应版本的机器人装配](https://huggingface.co/datasets/TianxingChen/RoboTwin2.0/blob/3dc3b798668feb99ac61cc9086d84cbcc3d79186/embodiments.zip) 中的相机与支架。Panda 采用等价的 D435 网格轴变换，按原光心和 MILLI 倾角修改了腕座。
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26) 和 [天机 Marvin Pro 夹爪版模型](https://docs.gentorobotics.ai/resources/downloads/)。
