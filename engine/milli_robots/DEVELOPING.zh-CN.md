# MILLI 本体接入与回归（内部开发）

在仓库根目录工作。每台机器人一个 `engine/milli_robots/models/<id>/` 目录。目录名就是评测 ID，使用小写英文字母开头，后续允许小写字母、数字和下划线。注册表在进程启动时读取。修改后重新启动评测进程，已运行的进程不会热切换。

## 接入一台双指夹爪机械臂

1. 新建本体目录，放入 `robot.json`、`model.xml`、引用的网格、资产来源和许可。模型使用米和弧度。内置加载器支持每臂 6 或 7 个关节、两个夹指关节、一个开度指令。双臂使用相同自由度，顺序固定为左、右。
2. 下面的例子假设有一台右臂六轴模型。各角度、力矩、开口和名字均为示意值，需按模型填写。初期只声明要调试的工位，在开发分支完成验证后再发布。

```json
{
  "enabled": true,
  "effort": [27, 30, 25, 12, 10, 7],
  "standby": [[0, 1.4, -1.2, 0, 1.3, 0]],
  "everyday": ["life/lens"],
  "industrial": [1],
  "backend": "rj45",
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
5. 模型需要预处理时，可用同目录 `adapter.py` 的 `build(robot)` 替代直接加载 XML。返回全新的 `(root, files, chains, mounts)`。参考 `models/ac/adapter.py` 和 `models/tianji/adapter.py`。注册阶段不导入仿真库或下载厂商模型。适配器是受信任的仓库代码，仅在实际构建时导入。
6. `everyday` 使用完整任务 ID，`["*"]` 覆盖所有生活任务。按需标定摘黄叶场景的 `balcony_lift` 和耳机参考动作的 `options.earbud_grasps`。参考动作参数不会进入策略输入。

## 工业适配

两类任务都用 `available(domain, task)` 查找本体，使用 `resolve` 检查选择。共享的模型入口为 `rig.compile_model(id, populate)`，工位用 populate 把物体装入 MJCF。运动学、关节目标、夹爪、相机、观测和标定接口分别位于 motion、rig、optics、signals 模块。

| backend | 作用 |
| --- | --- |
| `archive` | 现有工业适配器专用。受原始登记的任务和机器人组合限制，保留原标定、采样、动力学和判分。 |
| `rj45` | 使用共享模型构建 RJ45，声明 `industrial: [1]`。只允许 home、mounted 和自动选手。控制右臂，双臂本体左臂保持待机。沿用原生接触记录与终态判据。布局仅检查边界和初始碰撞，需另外验证抓取可达性。 |
| `adapter` | 特殊工位由本体目录的 `adapter.py` 定义 `industrial(robot, task, draw, settings, *, hand)`。返回环境和可重放的布局描述。可复用共享 RJ45 构建器。 |

新工业工位对接时参考 `../milli_layouts/shared_network.py`。保持确定性采样，使用 `draw.rng()`，布局不可行时抛出 `Infeasible`。提供 `reset_layout(seed, posture)`、`robot_interface()`、标准 step、report、specification、close，以及记录器需要的 `a.m` 和 `a.d`。保留物理判据、状态证据和受控关节语义。仅声明任务 ID 不会自动产生工位适配器。现有 M3 交接状态及双臂工装仍有专用物理实现。

## 增减和复测

- 暂停本体时将自己的 `enabled` 改为 false。也可移出目录。仅退出某一类任务时清空对应数组，并在移除 RJ45 后把 backend 改为 adapter。未指定机器人时默认使用 ac，停用后应显式指定本体。
- 固定评测的 948 项登记和 934 项可运行案例独立保留。不要为新机器人改写历史 CSV、索引数量或评分规则。保留原始模型和代码版本，以便重放。统一评测计划绑定本体覆盖表及规则指纹。增减本体后新建计划，旧计划在原始覆盖表下验证。
- 在仓库内运行下列检查。将 myrobot 替换为新目录名。每次录制使用新输出目录。hold 测试只检查接口和物理稳定性。

```bash
bash milli verify --engine
bash milli python tools/check_life.py --arm myrobot --include-expansion --seed 42
bash milli python tools/check_layouts.py --arm myrobot --number 1 --seed 42
bash milli test 1 runs/new-rj45 --arm myrobot --seed 42 --agent hold --observation proprio --frames 2 --raw-only
bash milli audit runs/new-rj45
bash milli life test lens runs/new-lens --arm myrobot --seed 42 --agent hold --observation proprio --frames 2 --raw-only
bash milli audit runs/new-lens
```

合入前还需检查真实多视角画面、多种种子、动作可达性、接触和反例。原始六本体回归使用 `bash milli python tools/test_robot_registry.py`。完整的接入示例见其中的 `test_directory_only_model`。开发接入无单独的用户命令或上传入口。
