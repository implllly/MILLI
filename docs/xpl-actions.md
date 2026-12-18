# MILLI 示教的关节与末端动作转换

先按 [XPolicyLab 接入说明](xpolicylab.zh-CN.md) 安装 MILLI、相邻的 XPolicyLab 和 `env_cfg`。以下命令在 MILLI 仓库根目录执行。`MILLI_XPL_DEMOS` 指向含 `everyday`、`industrial` 和 `catalog` 的完整示教快照。导出使用已有的合格示教，不需要 GPU 或策略权重。

## 支持的数据

| AC-One 数据源 | `--source` | `--task_name` | `--env_cfg_type` | `joint` 维数 | `ee` 维数 |
| --- | --- | --- | --- | ---: | ---: |
| Everyday 双臂 | `$MILLI_XPL_DEMOS/everyday` | `manifest.json` 中符合双臂 50 Hz 接口的任务，例如 `lens` | `milli_dual6` | 14 | 16 |
| M3 右臂 | `$MILLI_XPL_DEMOS` | `m3-insert`、`m3-drive`、`m3-cycle`，对应 04、05、08 | `milli_single6` | 7 | 8 |

Everyday 读取 `<task>/raw/<seed>/frames30.npz`、校准、质量和接口文件。双臂的控制顺序始终是左、右，即使某条示教只用右手操作。M3 读取 `catalog/eligible.jsonl`、`catalog/summary.json` 和 `industrial/m3/<编号>` 下的 `raw`、`qa`、`videos`。仅支持从 `ready` 启动的右臂示教。06、07 的交接初态需要按 `reference_case` 分组，暂不导出。此转换器没有七轴或左臂单臂示教源。

每个输出目录对应一种机器人和动作空间。每次变更任务、数据快照、数量或动作空间时选用新的 `--ckpt_name`。`--count` 取源清单前 N 条，其余列为留出集，至少留一条。导出检查种子和布局跨集合无重复，并将源清单和每个 HDF5 的 SHA-256 写入输出清单。原有 `milli_dual6` 的关节导出保持原清单格式，缺省动作类型为 `joint`。

```bash
bash milli xpl export --policy_name ACT --task_name lens --ckpt_name lens-ee \
  --source "$MILLI_XPL_DEMOS/everyday" --count 5 --env_cfg_type milli_dual6 --action_type ee

bash milli xpl export --policy_name ACT --task_name m3-insert --ckpt_name insert-joint \
  --source "$MILLI_XPL_DEMOS" --count 5 --env_cfg_type milli_single6 --action_type joint --hand right
```

## 动作与相机约定

每只手臂的最后一维是完整夹爪开口，单位米。关节模式前六维是绝对目标角，单位弧度。末端模式前七维是 TCP 的 xyz 米坐标和 wxyz 单位四元数。MILLI 原生观测和 `pose_base` 命令使用 xyzw，转换器和评测客户端分别在写入和读回时换序。

| 来源 | 10 Hz 第 i 帧实测状态 | 对应目标，N 为原始命令数 | 末端参考系 |
| --- | --- | --- | --- |
| Everyday | `state[3*i]` 与 `native_state[5*i]` 一致 | `native_action[min(5*i+4, N-1)]` | 各臂固定基座系，用 `env.forward(q, side)` 核验 TCP |
| M3 | `qpos_1khz[100*i]` 前六个关节和第七、第八个滑块位移之和 | `actions_joint_1khz[min(100*i+99, N-1)]` | 固定基座系，用 `env.forward(q, side)` 核验 TCP |

在每个 100 毫秒窗口起点采样实测状态，取窗口内最后一条绝对控制目标。对末端动作，单独计算该目标的正运动学。若末尾只有终态而无后续命令，则跳过该帧。转换是对原始控制目标的降采样，重新执行时可能产生不同的运动和任务结果。

三路 640×480 视频取 30 Hz 的第 `3*i` 帧，使用 XPolicyLab 的 `encode_image_bit` 写入带标记的 JPEG。`cam_head`、`cam_left_wrist`、`cam_right_wrist` 保留真实相机。单臂另以 HDF5 硬链接将 `cam_wrist` 指向 `cam_right_wrist`，供使用单腕相机名称的策略读取。

## 验证

```bash
MILLI_XPL_DEMOS="$MILLI_XPL_DEMOS" bash milli python tools/test_xpl_actions.py -v
```

这个 CPU 集成测试要求 `MILLI_XPL_DEMOS` 指向含上述两类资料的快照，未设置时会跳过。它在临时目录中分别转换 `m3-insert` 和 `lens` 的第一条示教，覆盖两种动作空间，调用上游 ACT 的 `data_transform`，逐帧对照状态和动作，抽检首、中、尾帧的 RGB 和仿真传感器位姿。测试不写共享的 `TASK_CONFIGS.json`。

对已经准备好 ACT 环境的用户，下列命令将上例中的单臂导出交给上游 ACT，随后单独核验结果。直接调用 `check_xpl_data.py` 会把验证结果输出为 JSON。

```bash
bash milli xpl prepare --policy_name ACT --task_name m3-insert --ckpt_name insert-joint \
  --env_cfg_type milli_single6 --action_type joint --hand right --upstream
bash milli python tools/check_xpl_data.py --source "$MILLI_XPL_DEMOS" --task m3-insert \
  --raw ../data/MILLI/insert-joint/milli_single6 \
  --processed ../XPolicyLab/policy/ACT/processed_data/MILLI/insert-joint/milli_single6-joint
```

内置 ACT、DP 训练与共享 LeRobot 导出使用双臂关节格式。其他动作格式的 ACT 训练由上游 `train.sh` 管理，需匹配相应权重、训练配置和评测接口。此处的验证范围截至 ACT 数据预处理。
