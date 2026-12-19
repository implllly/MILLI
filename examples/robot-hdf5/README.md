# MILLI 六款机器人与相机组件

独立 HDF5 仿真资产 v3，基于 [MILLI 634ab6f](https://github.com/milli-project/MILLI/tree/634ab6f26588c477457dd34b69f50df3f805e2ac/engine/milli_robots) 的六款注册本体。每个 HDF5 可单独加载。无需联网、外部网格、厂商压缩包或 MILLI 源码。使用这些文件时请从 HDF5 读取模型。直接调用原注册表新建场景仍会得到原版机器人。

[查看六款机器人、相机和碰撞体图册](MILLI-六款机器人-实体相机与碰撞体.pdf) · [文件 SHA-256](SHA256SUMS.txt) · [碰撞与夹爪检查结果](checks.json)

## 查看模型

在 `examples/robot-hdf5` 目录使用 Python 3.10、MuJoCo 3.16.0、NumPy、h5py 和 Pillow。只读取可信的模型文件。下载后可运行 `sha256sum -c SHA256SUMS.txt` 核对完整性。

```shell
python -m pip install mujoco==3.16.0 numpy==1.26.4 h5py pillow
python check.py ac.h5 panda.h5 --render views
python check.py --check --report repro.json
```

渲染命令输出整机、相机组件碰撞体、各机载相机的待机画面。省略文件名就处理同目录的六个 HDF5。命令行渲染用 MuJoCo 原生光照和空背景，图册另用了棚光和每格 50 mm 的参考平面。原生渲染需要可用的 OpenGL 环境。

```python
from check import read
from pathlib import Path
import mujoco as mj

m, d = read(Path("panda.h5"))
with mj.Renderer(m, height=480, width=640) as renderer:
    renderer.update_scene(d, camera="wrist")
    rgb = renderer.render().copy()
```

## 文件与机位

| 文件 | 总览与腕部 | 组件与近似 |
| --- | --- | --- |
| [ac.h5](ac.h5) | head、left_wrist、right_wrist | D405 腕机、ARX 连接件、两块按各自高清腕壳拟合的垫块。中央支架槽中装有简化外壳 |
| [panda.h5](panda.h5) | head、wrist | D435、降至 13.40 mm 的平台、26° 楔块。螺柱与掌侧孔位约有 1 mm 偏心，装配前需复核 |
| [piper.h5](piper.h5) | head、wrist | D435 和 RoboTwin 腕座。机身使用定向盒，支架使用凸包 |
| [dual_piper.h5](dual_piper.h5) | head、left_wrist、right_wrist | 两套 PiPER 腕机，各自跟随所在的第六连杆。中央立柱上装总览相机 |
| [l5.h5](l5.h5) | head、wrist | 使用原有 camera 网格。将原来简化的胶囊改为相机及连接臂的统一凸包 |
| [tianji.h5](tianji.h5) | head、left_wrist、right_wrist | 保留 Marvin Pro 的两台腕机和头部深度相机。为头部网格补碰撞体。两侧单目外壳也有碰撞网格，未新增观测通道 |

PiPER、双臂 PiPER、Panda 和 L5 的总览相机、立柱和横梁以 MILLI 场景为依据。相机外壳按 90 × 31 × 24 mm 近似。AC-One 头部采用适配槽口的 31.8 × 13.9 × 16.9 mm 仿真件，不能按完整 D405 尺寸使用。AC-One 两腕支架与高清腕壳的采样间隙分别为 3.17–5.76 mm 和 2.85–5.41 mm。垫块在固定接合面预留 0.1 mm 嵌入量，未建模紧固件和线缆。

## HDF5 结构和碰撞

- `/model` 为 MuJoCo 3.16.0 编译模型，`/state[0]` 为待机状态，根属性 `mask` 指定状态字段。用 `check.read` 返回模型和已恢复状态。记录没有任务轨迹或评测签名。
- `/source/model.xml` 和 `/source/assets/*` 保存可重新编译的 MJCF 和网格。编辑 XML 后请重新编译二进制并同步更新索引、状态和校验值。仅编辑 XML 不会改变 `/model`。
- `/cameras/<机位>` 含挂载父体、父体坐标系下的位置和四元数、垂直视场角、640 × 480 的内参，以及 `visual_geoms` 和 `collision_geoms` 两张名称表。可用 `m.geom(name).id` 查找。长度以米计，四元数按 w、x、y、z 排列。物理相机和仿真内参可能不同。
- 外观使用第 2 组，碰撞使用第 3 组。相机组件的 contype / conaffinity 分别为左腕 16 / 47、右腕 32 / 31、固定相机 1 / 62。继承 MILLI 同臂碰撞过滤，新增部件不改变本体质量和惯量。若要验证同臂手指和支架的间隙，使用显式距离查询，与接触事件分开判断。
- `/arms` 记录各臂的手指连杆、关节与开度映射。`/provenance` 保存来源和相关许可信息。请在再分发前核实网格授权范围。
- `checks.json` 记录每个模型的摘要、碰撞体名称和开度扫描。六份文件共 15 路相机，59 个相关碰撞体均通过半径 2 mm 探针的接触及分离测试。另测了 PiPER 底座垫块和天机的两侧头部外壳，未计入 59 个。探针测试遍历每个碰撞体的一个表面点，不能证明外形处处准确。
- 以不超过 1 mm 的开度间隔扫描九只手腕。最小手指间隙为 AC-One 右侧支架的 9.47 mm。该结果只针对建模的碰撞体，无法推断实机安全距离。执行具体操作前仍需检查工件、桌沿、其他连杆、另一只手臂及线缆相对整个轨迹的间隙。

## 来源与许可

各上游模型沿用各自的许可条件，见[第三方来源说明](../../THIRD_PARTY.md)和文件内的 `/provenance`。本目录直接提供获准公开分发的 Marvin Pro 仿真快照。`tianji.h5` 保留制作时的来源记录，原始网格的后续使用和再分发请遵守厂商条款。

- [RealSense D405 网格和坐标](https://github.com/realsenseai/realsense-ros/blob/960306819f45006ca3f903aa046bed32c509679a/realsense2_description/urdf/_d405.urdf.xacro) 与 [ARX D405 连接件](https://github.com/ARXroboticsX/ARX_Model/blob/a45e8dbb4b1844ae7aef62d16182e5f1724da6d3/standard/d405%E7%9B%B8%E6%9C%BA%E8%BF%9E%E6%8E%A5.STL)。
- [RoboTwin 对应版本的机器人装配](https://huggingface.co/datasets/TianxingChen/RoboTwin2.0/blob/3dc3b798668feb99ac61cc9086d84cbcc3d79186/embodiments.zip) 中的相机与支架。Panda 采用等价的 D435 网格轴变换，按原光心和 MILLI 倾角修改了腕座。
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26) 和 [天机 Marvin Pro 夹爪版模型](https://docs.gentorobotics.ai/resources/downloads/)。
