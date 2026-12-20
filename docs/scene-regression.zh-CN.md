# MILLI 场景重构回归记录

本页记录场景重构时原有 6 款机器人的回归结果。表中的 225 个组合不含后续接入的 7 款 Everyday 本体。当前支持范围见[机器人接口](robot-interface.zh-CN.md)。

在 Windows x64 本机以 `main` 的 `7e25028` 为对照，使用 Python 3.10、MuJoCo 3.16.0 和仓库锁定的依赖。Blender 相机使用独立的 Python 3.11 和 bpy 4.5.3。测试时保留原有的初姿检查、控制限制和评分条件。

## 结果

| 检查 | 本机结果 | 覆盖范围 |
| --- | --- | --- |
| 独立资产 | 203/203 通过 | 9 个分类，每个 MJCF 单独加载、步进、放入两份、逐个移除 |
| 编辑场景 | 45/45 通过 | 15 个工业工位、30 个生活场景。每个模板带参考机械臂和三部相机，检查增删前后的关节、控制、时间以及导出重载 |
| 参考装配 | 45/45 通过 | 按模板首项任务、AC-One 和种子 17 核对关节、驱动、求解参数、相机和约束数量 |
| 原任务对照 | 63/63 一致 | 双方各用 AC-One 和种子 17，比较初始观测与两次保持动作后的观测指纹、奖励、最终报告摘要 |
| 任务与机器人 | 225/225 通过 | 按模板启动，重置、执行一条保持指令、读取终局判分并关闭 |
| 控制接口 | 900/900 通过 | 225 个组合各测 joint、pose_base、delta_base、delta_tool，包含不可达动作的故障处理 |
| 固定用例 | 919/934 通过 | 对登记为可运行的全部用例尝试原种子启动、单步和判分。另 14 个原先明确排除的条目不在这 934 个之内 |
| 自动化测试 | 208 项通过，1 项跳过，另有 6 项新增集成测试通过 | 包含 6,262 个通过的子测试。缺少 MILLI_XPL_DEMOS 指定的外部验收数据，跳过 XPolicyLab 实际示范转换 |
| 原生库与捕获 | 通过 | 30 个 DLL 加载、ABI 和导出符号校验，6 款机器人探针与夹爪测试，RJ45 HDF5 捕获，稀疏相机和中断证据审计 |
| Blender 相机 | 通过 | mac-mag 生成 head、left_wrist 和 right_wrist 三路图像，完成一个控制周期 |

以上单步或短序列检查验证仿真能否运行、接口是否正常、结果是否与基线一致。保持动作通常不会完成装配。没有为 934 个用例分别运行完整的任务求解策略。

## 固定用例的 15 项启动失败

将未修改的提交单独解包，使用同一运行环境、原生库和原种子复跑以下 15 项，均在相同的启动检查被拒绝。未改动任务、替换种子、移除用例或降低阈值。运行 `tools.check_scene_tasks --group cases` 将如实报告失败并返回非零退出码。

| 失败类别 | 用例键 |
| --- | --- |
| USB-C 起点视野遮挡 | `usb_c/common/10/l5` |
| USB-A 起点视野遮挡 | `usb_a/common/00/l5`、`usb_a/common/01/l5`、`usb_a/common/02/l5`、`usb_a/common/03/l5`、`usb_a/common/09/l5`、`usb_a/common/11/l5` |
| USB-A 候选姿态存在遮挡、不可达或接触 | `usb_a/common/01/piper` |
| ICSP 扩展布局无可见、可达且无碰撞的起点 | `icsp/extended/00/piper`、`icsp/extended/02/l5`、`icsp/extended/02/panda`、`icsp/extended/04/l5`、`icsp/extended/04/panda`、`icsp/extended/06/l5`、`icsp/extended/06/panda` |

## 历史动作回放

两个版本生成的 `verdict.json` 分别逐字节相同。当前机器重放新生成的轨迹时，物理和观测的精确审计都通过。与仓库中更早的历史归档比较时有以下差异。

- 桥板抓取 31 号完整执行 1,963 步，通过严格判分。动作、检查项和奖励与归档一致，观测未逐位复现。
- RJ45 01 号在第 1 步触发 `unreachable_pose`，未完成归档中的 271 步。两个版本均如此，严格判分均为失败。

## 复跑

从仓库根目录运行。构建和调用方式见[场景说明](scenes.zh-CN.md)。抽查历史动作时使用未占用的输出目录。

```powershell
.\milli.cmd python -m tools.check_scene_assets -v
.\milli.cmd python -m tools.test_scene_integration -v
.\milli.cmd python -m tools.check_scene_tasks --group pairs --workers 2
.\milli.cmd python -m tools.check_scene_tasks --group cases --workers 2
.\milli.cmd python -m tools.check_robot_interface --all --commands joint pose_base delta_base delta_tool
.\milli.cmd python -m tools.check_robot_assets --check
.\milli.cmd python -m pytest tools -q -rs
.\milli.cmd demo runs/replay31 --number 31
.\milli.cmd demo runs/replay01 --number 1
.\milli.cmd smoke
.\milli.cmd verify --engine
```
