# 独立 MJCF 资产与可编辑场景

在仓库根目录运行示例。请按仓库安装说明配置 MuJoCo 3.16.0 和物理依赖。密封圈需要重新编译原生库，已有 Windows 环境可运行 `.\install.cmd --rebuild`。以下命令适用于 Windows PowerShell。已安装完整 MILLI 时也可以用 `.\milli.cmd python` 调用模块。

```powershell
python -m tools.scene --list
python -m tools.scene --list --category electronics
python -m tools.scene scenes/industrial/bearing.json --view
python -m examples.scene
```

## 从场景进入完整仿真

45 个模板覆盖 15 个工业工位和 30 个生活场景，对应 63 项任务。默认加载种子 17 的参考装配，包含 AC-One、本工位的工具、相机、驱动和初始控制目标。生活任务的可编辑场景从静置前的关节姿态开始。原任务会在首次观测前完成静置和碰撞检查。

```python
from milli_sim import Scene, open_task

layout = Scene.load("scenes/industrial/bearing.json")
print(layout.tasks)  # bearing-lock, bearing-seat, circlip
with layout.open_task("bearing-seat", robot="ac", horizon=20) as task:
    from precisionbench.catalog import hold
    obs, info = task.reset(seed=17)
    obs, reward, terminated, truncated, info = task.step(hold(obs))
    print(task.interface(), task.report()["strict"])

# 使用登记用例的原始种子
with open_task(case_key="base/01-ac-n00", horizon=1) as task:
    obs, info = task.reset(seed=task.case.seed)
```

`open_task(task_id="zipper", robot="ac")` 可直接按任务名启动。默认观测为 `proprio`，可传 `observation="rgb_proprio"` 开启 Blender 相机。通过 `task.env` 访问完整原生环境，包括正向运动学、动作空间和任务规格。进入上下文后工作目录暂时切到 engine，输出文件请提前解析绝对路径。每次重置后重新获取 `task.model` 和 `task.data`。

```powershell
python -m tools.scene scenes/industrial/bearing.json --task bearing-seat --steps 1
python -m tools.scene scenes/everyday/mac_mag.json --task --seed 17 --rgb runs/mac-views
python -m tools.scene scenes/industrial/rj45.json --task --robot piper --view
```

省略任务名时使用模板中第一项。任务模式的 `--steps` 按控制周期发送保持动作，编辑模式按 MuJoCo 物理步计数。保持动作可验证物理和判分通路，通常不会完成任务。

## 添加和移除物体

```python
from milli_sim import Scene

scene = Scene(timestep=0.00002)
scene.add("workbench", position=(0.4, 0, -0.015))
scene.add("panda", name="arm")
first = scene.add("bearing", position=(0.4, 0.1, 0.04))
scene.step(100)

second = scene.add("bearing", position=(0.4, -0.1, 0.04))
print(scene.data.body(second + "/bearing").xpos)
scene.remove(first)
scene.step(100)

scene.save("assembly.json")
scene.export_mjcf("assembly.xml")
```

`add` 返回实例名。上例两只轴承分别叫 `bearing` 和 `bearing_2`。也可以显式传入唯一的 `name`。位置单位为米，旋转 `quat` 是单位四元数，按 MJCF 的 w、x、y、z 排列。姿态相对于每个资产的建模原点。默认保留原有运动副，`fixed=True` 可移除根部自由关节，保留夹爪或轴承内部的运动副。原本固定的装置仍然固定。

首次调用 `compile()` 或 `step()` 前可批量添加物体。首次编译后，在两次仿真步之间调用 `add` 或 `remove` 会先构造候选模型，成功后才替换当前场景。保留同名关节的位置、速度、热启动量、执行器控制及激活状态、外力、运动捕捉位姿、等式开关和仿真时间。接触重新计算。请从 `scene.model` 和 `scene.data` 重新获取句柄，刷新依赖数字 ID 的控制器和查看器。不要在物理步进行时从另一个线程修改场景。

## 修改已有布局

[scenes/industrial](../scenes/industrial) 包含 15 个工业工位，[scenes/everyday](../scenes/everyday) 包含 30 个生活场景。用 `Scene.load(path, mounted=False)` 或 `--unmounted` 可以只装配工件及夹具。也可用 `scene.remove("arm")` 取下原装机械臂。请在添加机器人后检查可达性、初始碰撞和不同工位之间的碰撞掩码。

```powershell
python -m tools.scene scenes/industrial/rj45.json --remove rj45_plug --add rj45_plug new_plug 0.31 0.08 0.12 --steps 10 --save runs/custom.json --export runs/custom.xml
python -m tools.scene runs/custom.json --view
```

命令行先移除，再添加。每条 `--add` 依次指定资产 ID、实例名、X、Y、Z。可以重复指定。使用空闲的输出文件名。

- `Scene.load("assembly.json")` 读取可编辑布局。JSON 记录资产 ID、实例名、初始变换、固定选项和物理步长。存档不包含运行时速度或完整仿真状态。
- `export_mjcf` 导出原生 MJCF 和同名的 `_files/` 资源目录。复制时请一起携带。导出器通过 `<attach>` 组合原始 XML，避免微小惯量被重新格式化。可直接使用 `mujoco.MjModel.from_xml_path("assembly.xml")` 打开。
- 导出文件中带初始控制或关节状态的场景包含 `initial` 关键帧。用 `mj.mj_resetDataKeyframe(m, d, m.key("initial").id)` 恢复。单独的 XML 只保存 MuJoCo 模型。MagSafe 磁力、耳机和盒盖载荷、密封圈非线性材料力通过 `Scene.step()` 调用原物理代码，增删后自动重新绑定。
- `open_task()` 按原任务采样器和注册机器人生成一轮新仿真。编辑过的场景仍支持仿真、增删、保存和导出，但不能直接作为原任务计分。需要保留原始任务时，请将编辑结果另存。原 `milli_sim.environment` 入口继续可用。

## 资产目录

每个功能组件放在 `assets/<category>/<id>/`。子目录下包含独立可编译的 `model.xml`、描述文件 `asset.json` 和必要的 `meshes/`。几何使用米和弧度。当前资产库共 9 类、210 项。

| 分类 | 内容 | 示例 ID |
| --- | --- | --- |
| robots | 含相机、末端与驱动的机器人整机 | ac、panda、piper |
| grippers | 单独使用的腕端和夹爪组件 | panda_right_gripper |
| sensors | 机身、腕部相机和支架 | ac_head、panda_wrist |
| electronics | 电子与连接件 | rj45_plug、rj45_socket、icsp_header |
| industrial | 工业工件与机械组件 | shaft、bearing、circlip、m3_screw |
| fixtures | 工装和支撑面 | workbench、bearing_pickup、usb_c_target |
| everyday | 生活物品 | camera、camera_lens、bottle_cap |
| tools | 工具 | hex_key |
| tooling | 带标定工具的参考机械臂，共用 robots/ac 网格 | ac_expander、ac_rj45、ac_everyday |

[13 款机器人](../assets/robots/)均包含完整装配。每款本体的 `model.xml` 引用同目录下的 `meshes/`，`asset.json` 记录关节链和机位。通过任务接口加载内置本体时，还会校验[对应的 HDF5 快照](../engine/milli_robots/ASSETS.zh-CN.md)。

`sensors/` 和 `grippers/` 分别提供原有六款本体的 15 个独立相机组件和 9 个夹爪组件。新增七款本体的相机和夹爪随整机提供。独立相机与夹爪使用原挂载坐标系，作为单独组件放置时不会自动替换整机中的部件。工件的碰撞几何和 Blender 外观模型仍可分别编辑。模型许可见 [THIRD_PARTY.md](../THIRD_PARTY.md) 和原始 HDF5 的来源记录。

## 新建资产

例如在 `assets/industrial/block/` 添加两个文件。全局唯一 ID 必须和文件夹同名，以小写字母开头，其余可用小写字母、数字和下划线。

`asset.json`

```json
{"id":"block","category":"industrial"}
```

`model.xml`

```xml
<mujoco model="block">
  <compiler angle="radian"/>
  <worldbody>
    <body name="block">
      <freejoint name="free"/>
      <geom type="box" size=".01 .01 .01" mass=".02"/>
    </body>
  </worldbody>
</mujoco>
```

创建新的 Scene 即可发现资产。也可以传入 `Scene(directory="my_assets")` 使用单独的分类目录。使用相对网格路径，避免跨目录引用和依赖全局编译设置。布局的 `option` 保存工位求解参数，`mount` 保存已装配的机械臂与初始驱动目标，`instances` 保存其余组件。USB-A 和 USB-C 使用相同的手臂装配，各自保留不同的接触参数。只有经过任务标定并注册到机器人接口的本体才能参加原有评测。

## 校验

```powershell
python -m tools.check_scene_assets -v
python -m tools.test_scene_integration -v
python -m tools.check_scene_tasks --workers 2
python -m tools.check_robot_assets --check
python runner/milli.py verify --engine
```

第一项逐个加载资产、添加两个实例并移除、验证状态迁移和失败回滚，逐场景重新加载导出文件并核对惯量、位置及碰撞属性。`check_scene_tasks` 对每个可运行登记用例和支持的任务与机器人组合执行重置、一次保持动作、判分和关闭，并对照 45 个参考装配的驱动、相机和求解参数。发布清单和机器人摘要会感知源码及模型变化。修改已有资产后，请重新生成评测计划，保留变更记录。
