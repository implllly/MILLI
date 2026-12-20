# MILLI 本体接入与回归（内部开发）

在仓库根目录工作。每台机器人一个 `engine/milli_robots/models/<id>/` 目录。目录名就是评测 ID，使用小写英文字母开头，后续允许小写字母、数字和下划线。注册表在进程启动时读取。修改后重新启动评测进程，已运行的进程不会热切换。

13 款内置本体的 `robot.json` 通过 `options.assembly` 指定同目录的 `robot.h5`。加载器校验这份参考快照，然后从 `assets/robots/<id>/` 读取 `model.xml`、`asset.json` 和 `meshes/`。工位再添加夹具、工具和场景。详见[机器人模型与快照说明](ASSETS.zh-CN.md)。

## 接入一台双指夹爪机械臂

1. 新本体可直接用 XML 接入，无需先生成 HDF5。在新目录放入 `robot.json`、`model.xml`、引用的网格、资产来源和许可。模型使用米和弧度。内置加载器支持每臂 6 或 7 个关节、两个夹指关节、一个开度指令。双臂使用相同自由度，顺序固定为左、右。
2. 下面的例子假设有一台右臂六轴模型。各角度、力矩、开口和名字均为示意值，需按模型填写。初期只声明要调试的工位，在开发分支完成验证后再发布。

```json
{
  "enabled": true,
  "effort": [27, 30, 25, 12, 10, 7],
  "standby": [[0, 1.4, -1.2, 0, 1.3, 0]],
  "everyday": ["life/lens"],
  "industrial": [],
  "options": {
    "chains": [{
      "side": "right",
      "wrist": "link6",
      "pads": ["pad_left", "pad_right"],
      "joints": ["j1", "j2", "j3", "j4", "j5", "j6", "finger1", "finger2"],
      "sign": -1,
      "gap_max": 0.07,
      "home": [0, 1.4, -1.2, 0, 1.3, 0]
    }],
    "mounts": {"head": "base_link", "wrist": "link6"}
  }
}
```

3. `standby` 是复位时每条机械臂的待机角，`home` 是逆运动学初始值。夹指开度以米计，`sign` 为两个夹指关节的联动符号。每臂提供名为 `right_tcp` 或 `left_tcp` 的 site。单臂相机按 `head, wrist` 排列，双臂按 `head, left_wrist, right_wrist` 排列。相机固定在声明的父 body 上。默认由垂直视场角计算内参。
4. 外观几何使用 group 2，碰撞几何使用 group 3 或带 collision 的 class。双臂 link 名无法按已有约定识别时，使用 `options.collision_sides` 把 body 名映射到 `left`、`right`、`fixed`。共享构建器会重建执行器、等式约束、接触等配置。多指手、吸盘及依赖专用传动的模型需要扩展控制与观测接口。
5. 模型需要预处理时，可用同目录 `adapter.py` 的 `build(robot)` 替代直接加载 XML。返回全新的 `(root, files, chains, mounts)`。适配器是受信任的仓库代码，仅在实际构建时导入。
6. `everyday` 使用完整任务 ID，`["*"]` 覆盖所有生活任务。按需标定摘黄叶场景的 `balcony_lift` 和耳机参考动作的 `options.earbud_grasps`。参考动作参数不会进入策略输入。

## 在两类任务中使用同一个本体

`milli_sim.environment` 接受统一任务 ID 和机器人 ID。先复位，再读取由工位和布局确定的可控臂。下面的代码对同一台 PiPER 执行两次单步测试。

```python
import numpy as np
import milli_sim

for task_id in ("rj45", "lens"):
    with milli_sim.environment(task_id=task_id, robot="piper",
                               observation="proprio", command="joint", horizon=1) as (_, env):
        obs, _ = env.reset(seed=42)
        port = env.interface()
        assert port.version == "milli.robot/1"
        assert port.active_sides == ("right",)
        position, rotation = env.forward(obs["q"])
        env.step(np.r_[obs["target_q"], obs["target_gripper"]])
```

- `available(domain, task)` 返回可选本体，`resolve` 检查选择。`industrial` 和 `everyday` 仅声明适用范围。注册表拒绝未知字段和没有工业安装标定的组合。
- `rig.base(id)` 构造新 MJCF、资产、关节链和相机安装表。工位可以附加工具、零件、基座定位和接触规则。`rig.chains_for`、`rig.onboard_for` 按名字识别安装后的关节与相机。`rig.compile_model(id, populate)` 可在编译前通过回调加入场景。
- `motion.Arm` 负责正逆运动学、开度和控制目标。`protocol` 模块定义指令、观测模式和频率。`signals` 生成观测和接口，`optics` 读取相机内参。彩色图像均为 4∶3。L5 腕部相机按原始画面中央的 960×720 区域标定。
- `mounted_sides` 是本体上安装的臂，`active_sides` 决定观测和动作顺序。每臂先给关节角或位姿，再给夹爪开度。双臂依次拼接左、右两个动作块。工具位姿使用各臂固定基座坐标系，长度单位为米，角度单位为弧度，四元数顺序为 xyzw。多臂调用 `env.forward(q, side)` 时需指定一条活动臂并传入该臂的关节向量。
- 布局选择、抓取可达性检查、夹具、物理判据和证据记录由工位负责。新工位用 `draw.rng()` 确定性采样，不可行时抛出 `Infeasible`。在 `milli_layouts` 按工位接入构建器，复用现有的复位、动作和标定流程。机器人目录的 `adapter.py` 只构建本体。

## 支持范围与回归

当前 Industrial 有 45 个任务与本体组合。AC-One 支持全部 33 项，PiPER、L5、Panda 各支持 1、2、3、9 四项。13 款本体均可用于 30 项 Everyday 任务，其中 9 款仅参加 Everyday。新增工业安装时，先完成工位定位、工具、碰撞与可达性验证，再更新注册表的安装范围和对应的 `industrial` 列表。双臂本体在单臂工位可能只有一条活动臂，默认仍提供全部已安装相机。

暂停本体时将其 `enabled` 改为 false 或移出目录。退出一个领域时清空对应数组。默认本体为 ac，停用后请显式指定其他本体。

计划中的 `robot_sha256` 绑定生效的机器人配置、共享模型与控制代码、本体目录和内置资产。固定计划按本体保存摘要，内置本体的摘要覆盖 `assets/robots/<id>/` 下的模型、元数据和网格，也包含 `robot.h5`。改动这些输入后重新启动进程并生成新计划。旧版计划和旧的评分规则摘要不能用于新提交。

从仓库根目录运行检查。接入示例见 `tools/test_robot_registry.py` 的 `test_directory_only_model`。单步检查只验证接口、姿态和物理稳定性。合入前还应检查多视角图像、多个种子、动作可达性、物理接触和反例。

```bash
bash milli verify --engine
bash milli python tools/test_robot_registry.py
bash milli python tools/check_life.py --arm piper --include-expansion --seed 42
bash milli python tools/check_layouts.py --arm piper --number 1 2 3 9 --seed 42 --paired
bash milli python tools/check_layouts.py --arm ac --number 6 10 --action delta_tool --seed 42
```
