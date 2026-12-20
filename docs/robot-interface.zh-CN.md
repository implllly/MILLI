# Industrial 和 Everyday 机器人接口

`milli.robot/1` 适用于两个任务域。每台机器人只注册一个模型、关节链、驱动器、夹爪和相机配置。13 款内置机器人使用[独立 MJCF 模型](../assets/robots/)。`engine/milli_robots/models/<id>/robot.json` 声明支持范围和模型参数，同目录的 [HDF5 快照](../engine/milli_robots/ASSETS.zh-CN.md)用于校验。任务负责摆位、接触工具、初始物体、动作预算及判分。新计划绑定机器人摘要，修改模型后应重新生成评测计划、动作数据和策略匹配配置。

## 接入策略

在安装好的仓库根目录运行 `python -m examples.environment`。以下策略保持各臂最近的目标角和夹爪开口。同一份代码适用于单臂、双臂与七轴机器人。

```python
import numpy as np
from milli_sim import environment

for name in ("rj45", "lens"):
    with environment(task_id=name, robot="ac", command="joint",
                     observation="proprio", horizon=1) as (_, env):
        obs, _ = env.reset(seed=0)
        port = env.interface()
        print(port.version, port.task_id, port.robot, port.active_sides)
        gap = obs["target_gripper"]
        q = obs["target_q"].reshape(len(gap), -1)
        command = np.column_stack((q, gap)).ravel()
        obs, reward, terminated, truncated, _ = env.step(command)
        print(env.report()["strict"])
```

`task_id` 使用 [统一目录](../milli_eval/dimensions.py)中的短名。可用 `from milli_eval.protocol_v2 import catalog` 查询 `catalog()[name]["robots"]`。Industrial 支持 45 个已标定组合，Everyday 支持 390 个组合。在已有工位上添加机器人仍需验证夹具、可达范围与碰撞。开发流程见[接入新本体](../engine/milli_robots/DEVELOPING.zh-CN.md)。

## 复位与选臂

- 每次 `reset(seed=n)` 后重新读取 `env.interface()`。同一布局允许明确选择的工位支持 `hand="left"` 或 `hand="right"`。选定的手不可用时拒绝该请求，避免偷偷换手或更换布局。
- `mounted_sides` 记录本体安装的臂，`active_sides` 决定动作与本体观测的顺序。双臂同时动作时先左后右。单臂本体使用 `("right",)`，其 `control_hand` 为 `single`。
- AC-One 的 RJ45、USB 和 ICSP 由工位及布局选臂。M3 使用右臂。双臂装配及双臂 Everyday 任务同时控制两臂。相机数量与动作块数相互独立。
- `home` 读取机器人注册的待机关节角。装有专用工具的工位按工具限制设置开度。Industrial 提供预抓取姿态 `ready`，06 和 07 在接触交接状态 `handoff` 起步。部分 Everyday 场景需要抬臂避障。
- 任何控制臂都可用 `p, R = env.forward(q, side)` 计算单臂 TCP 在对应固定基座系下的位置和旋转矩阵。只控制一只手时可省略 `side`。传入纯关节向量，不含夹爪。

## 动作与传感器

每个动作块最后一项都是**绝对夹爪总开口，单位为米**，两指驱动由模型换算。上下限见 `port.low` 和 `port.high`。四元数顺序统一为 xyzw。

| 命令 | 单臂动作块 | 长度 |
| --- | --- | --- |
| `joint` | 绝对关节角（弧度）和开口 | 关节数 + 1 |
| `pose_base` | 基座系 XYZ（米）、单位四元数和开口 | 8 |
| `delta_base` | 沿基座轴的平移（米）、旋转向量（弧度）和开口 | 7 |
| `delta_tool` | 沿工具轴的平移（米）、旋转向量（弧度）和开口 | 7 |

两种增量都以**上一次命令目标**为参考。设该目标的 TCP 为 `(p, R)`，平移为 `v`，旋转向量对应矩阵为 `A`。基座增量得到 `(p + v, A @ R)`，工具增量得到 `(p + R @ v, R @ A)`。所有活动臂先完成校验与求解，再向驱动器线性插值。共用[控制频率表](../engine/milli_robots/protocol.py)。工位保留独立的接触积分步长。

`proprio` 和 `rgb_proprio` 都返回 `q`、`dq`、`finger_q`、`gripper`、`tcp`、`target_q` 和 `target_gripper`，按活动臂顺序展平。每臂的 `finger_q` 有两个原始滑块位置。`tcp` 为实测位置与姿态。所有模式含 `instruction` 和 `time_s`。`state` 另含工位专属特权信息。

`rgb` 和 `rgb_proprio` 提供 `images` 与 `exposure_s`。默认安装视角是单臂的 `head, wrist` 或双臂的 `head, left_wrist, right_wrist`。图像为 4∶3、HWC、uint8。标定见 `port.calibration["cameras"]`。两域均支持 `on_demand=True` 延迟读取。复位或关闭环境前应完成读取。

## 错误与验收

输入形状、范围、有限性或四元数不合法时抛出 `ValueError`。合法但逆解不可达时结束回合，返回奖励 −1、`terminated=True` 和 `truncated=False`。报告中 `fault="unreachable_pose"`，严格判分失败。不会写入任一臂的目标，也不会推进物理时间。该次尝试仍进入动作记录，因此末尾可能出现两个相同的时间戳。

两个任务域的 `env.report()` 都返回由 Python 原生标量、列表和字典组成的数据。直接评测和保存为 JSON 后再评测应得到相同结论。

在仓库安装的 Python 环境中运行以下检查。全量检查使用原生物理模块和源码中自带的 13 款机器人资产。

```bash
python -m tools.check_grippers
python -m tools.check_robot_interface --all
python -m tools.check_robot_interface --commands delta_base delta_tool
python -m tools.check_views
```

检查覆盖模型及相机标定、动作维度、同一机器人跨域正运动学、一致的本体观测和双臂动作原子性。装配成功率需要另行使用策略跑完整时长评测。
