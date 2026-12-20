# 将 MILLI 接入 XPolicyLab

[English](xpolicylab.md) · [策略选项](../examples/xpolicylab/README.md) · [验证使用的 XPolicyLab 版本](https://github.com/XPolicyLab/XPolicyLab/tree/4973a1a674081d36e87e2840e10fa335c0a0fe4c)

在策略自带的 `eval.sh` 中将第一个参数设为 `MILLI`。模型运行在策略环境，仿真、证据记录和判分由 MILLI 完成。其他 MILLI 策略不需要安装 XPolicyLab。

## 从 MILLI 目录安装

建议新建工作区，两个仓库并排放置，目录名分别为 `MILLI` 和 `XPolicyLab`。已检出兼容版本时可跳过 Git 命令。

```bash
bash install.sh
git clone --filter=blob:none --no-checkout https://github.com/XPolicyLab/XPolicyLab.git ../XPolicyLab
git -C ../XPolicyLab sparse-checkout init --cone
git -C ../XPolicyLab sparse-checkout set client_server utils policy scripts
git -C ../XPolicyLab checkout 4973a1a674081d36e87e2840e10fa335c0a0fe4c
bash milli xpl setup --dry-run
bash milli xpl setup
bash milli xpl setup --check
```

安装程序在 MILLI 的虚拟环境内安装客户端，并在工作区完成以下本地注册。

| 工作区相对路径 | 用途 |
| --- | --- |
| `env_cfg/` | 四种机器人配置、仿真槽位和运行时维度 |
| `scripts/eval_policy.sh` | 按 Benchmark 名称转发给 MILLI 客户端 |
| `XPolicyLab/utils/robot/_robot_info.json` | 统一训练脚本和运行时的机器人维度 |
| `XPolicyLab/utils/data_loader.py` | 注册 MILLI 的 xspark v1.0 轨迹格式 |
| `data/MILLI/<数据集>/<机器人配置>/` | 导出后的轨迹、来源校验值和留出布局 |

相邻 XPolicyLab 仓库会有两处本地注册改动，可用 `git -C ../XPolicyLab diff` 检查。所有策略和启动脚本保持原样。重复安装会复用一致的配置，遇到冲突会停止。已有 Bash 评测脚本时，先检查文件，再用 `bash milli xpl setup --chain` 添加 MILLI 分支，保留其他基准的处理逻辑。自行维护入口时可将 MILLI 参数原样转发给 [eval_policy.sh](../examples/xpolicylab/eval_policy.sh)。Linux 无显示器环境需安装 OSMesa 或设置可用的 `MUJOCO_GL` 后端。

## 用原版评测脚本启动

上游示例依赖 Conda。策略环境需安装模型依赖，评测环境需有 PyYAML。示例可以共用一个环境。仿真仍使用 `MILLI/.venv`。

```bash
conda create -n milli-demo python=3.10 pip -y
conda run -n milli-demo python -m pip install ../XPolicyLab
MILLI_XPL_FRAMES=2 MILLI_XPL_OBSERVATION=proprio MILLI_XPL_OUT="$PWD/runs/native-demo" \
  bash ../XPolicyLab/policy/demo_policy/eval.sh MILLI lens demo milli_dual6 joint 0 0 0 milli-demo milli-demo
bash milli xpl results --out runs/native-demo
bash tools/check_xpl_native.sh milli-demo milli-demo runs/native-suite
```

最后一条命令会另起服务，运行两个任务、每项两个种子。短测只检查接口，`success_rate` 保持为空。正式评测请移除限帧参数，使用新的输出目录。可查看 `summary.json`、`episodes.csv`、`eval/evaluation.json` 和 `eval/report.html`。没有留出清单时按指定种子选布局。可通过 `MILLI_XPL_MANIFEST` 指定数据导出的留出清单。

## 查询任务和准备数据

```bash
bash milli xpl tasks
bash milli xpl plan --arm ac --env_cfg_type milli_single6 --tasks all --out runs/single.json
bash milli xpl plan --arm ac --env_cfg_type milli_dual6 --tasks all --out runs/dual.json
bash milli python tools/xpl_catalog.py --compatibility
bash milli xpl inspect --policy_name ACT --ckpt_name lens40
```

注册表包含 33 项工业和 30 项 Everyday 任务。AC-One 可分为 9 项单臂和 54 项双臂。按任务加载权重的模型应分开启动。支持语言指令的模型可通过 `MILLI_XPL_TASKS=lens,ffc`、`MILLI_XPL_SEEDS=20,21` 在同一服务运行多项任务。每个回合重置策略。批量 RPC 使用单个环境槽位 `env_idx=0`。接入新策略前请核对[任务和判分](xpl-tasks.md)及[模型限制](xpl-compatibility.md)，部分策略依赖特定机器人、观测、动作或外部服务。

`MILLI_XPL_DEMOS` 指向含 `catalog/`、`industrial/` 和 `everyday/` 的示教目录。每种动作格式使用独立数据集名。在策略环境中执行预处理和训练。以下示例假设已安装 ACT 并激活其环境。

```bash
bash milli xpl export --source "$MILLI_XPL_DEMOS/everyday" --task_name lens --ckpt_name lens40 --count 40
(
  cd ../XPolicyLab/policy/ACT
  export PYTHONPATH="$(cd ../../.. && pwd):$(cd ../.. && pwd)"
  bash process_data.sh MILLI lens40 milli_dual6 joint
  # 需要训练时才在 GPU 节点执行下一行。
  # bash train.sh MILLI lens40 milli_dual6 joint 0 0
)
```

[动作转换](xpl-actions.md)支持 AC-One Everyday 双臂及工业 M3 右臂从准备姿态开始的 04、05、08。使用 `--action_type ee` 时通过正向运动学计算绝对末端目标。七轴配置可用于评测，当前原始示教转换限上述六轴数据。MILLI 的 ACT、DP 固定划分训练器使用双臂关节数据。直接运行策略原生训练脚本时，训练和验证划分取决于各自实现。

## 连接已有服务

终端一启动官方 `demo_policy`。这个模型只返回两步全零关节目标，仅用于仿真接口检查。

```bash
PYTHONPATH="$PWD/.." .venv/bin/python -u ../XPolicyLab/setup_policy_server.py \
  --config_path ../XPolicyLab/policy/demo_policy/deploy.yml --host 127.0.0.1 --port 19000 \
  --overrides bench_name=MILLI env_cfg_type=milli_single6 action_type=joint
```

终端二运行单臂 RJ45，保持服务运行。重复测试请换新的输出目录。

```bash
export MILLI_XPL_URL=ws://127.0.0.1:19000
bash milli run base/01-ac-n00 runs/xpl-check --agent milli_xpl:make --observation proprio --frames 3 --record
bash milli audit runs/xpl-check
```

完整安装还可以连续检查固定布局、随机布局和生活任务，查看 `runs/xpl-suite/report.html`。

```bash
bash milli eval --plan examples/xpolicylab/eval.json --out runs/xpl-suite --video-width 320 --video-fps 10
bash milli verify-export runs/xpl-suite
```

## 切换到训练好的策略

1. 在服务端按目标策略 README 安装依赖、加载权重。稀疏检出可用 `git -C ../XPolicyLab sparse-checkout add policy/<策略目录>` 取对应源码。使用该策略的 `setup_eval_policy_server.sh` 或 `setup_policy_server.py`。训练配置要与权重和 MILLI 的本体、操作臂、相机、控制频率、坐标系及夹爪单位一致。示例配置只描述运行时维度。
2. 将 `MILLI_XPL_URL` 指向可信服务。默认连接本机 19000 端口。单个服务只允许一个活动连接，连续回合沿用同一 `MILLI_XPL_EVALUATION_ID`（默认 `milli`），每轮生成独立随机 trial ID。并行评测需独立服务。连接重试预算 `MILLI_XPL_CONNECT_TIMEOUT` 默认 30 秒，单次请求 `MILLI_XPL_TIMEOUT` 默认 120 秒。
3. 对 `run`、`test`、`life test` 或 `eval` 指定策略入口。选择 `milli_xpl:make` 时，按 MILLI 动作块调用一次 `update_obs` 和 `get_action`。选择 `milli_xpl:stream` 时，每个控制步发送观测，动作块耗尽才请求下一块，与官方示例的中间帧节奏一致。此时 MILLI 的查询计数包含只更新观测的调用。两者都先校验完整动作块，最多执行前 `--chunk` 步，不插值。每轮先 `reset`，正常结束发送 `trial_end`，出错关闭连接并保留错误。

## 数据约定

- 仅发送 `instruction`、`additional_info.frequency`、`vision` 和 `state`。支持 `rgb_proprio`、`proprio`、`rgb`，禁用特权 `state` 模式。布局、种子、真值、奖励、目标关节和外部回放机位均不发送。
- `vision[相机].color` 为原始 HWC uint8 RGB。`head` 对应 `cam_head`。单臂腕部对应 `cam_wrist`，双臂为 `cam_left_wrist`、`cam_right_wrist`。AC-One 单侧控制时仅工作腕映射到 `cam_wrist`，另一侧若可见则保留侧别。缺失视角不补图。可在评测计划中用 `input_cameras` 选定原始机位。
- 按 `control_hand` 和接口宽度确定单臂或双臂。单臂用 `milli_single6` 或 `milli_single7`，双臂用 `milli_dual6` 或 `milli_dual7`，数字为每臂关节数。三路图像不代表双臂控制。双臂字段加 `left_`、`right_` 前缀，先左后右。
- `--action joint` 对应 `action_type=joint`，每臂按 `arm_joint_state` 绝对角度（弧度）、`ee_joint_state` 总开口（米）排列。夹爪值不做归一化或电机角换算。
- `--action pose_base` 对应 `action_type=ee`，每臂为 `ee_pose` 与总开口。位置单位为米。XPolicyLab 的四元数为 wxyz，MILLI 为 xyzw。两个任务域均使用当前机械臂的固定基座系。
- 接收动作字典序列或二维数值数组。空块、字段缺失、维度错误、非有限数、非单位四元数及越界动作都会终止本轮。模型需要在服务端完成反归一化。使用绝对动作目标。批量 RPC 由 deploy.yml 控制，也可选择受信任的本地 deploy.py 循环。

## ACT 数据、训练与闭环评测

完成安装后，在 GPU 节点从 MILLI 目录运行。将 `ACT_PYTHON` 设为已装好 [ACT 依赖](../examples/xpolicylab/README.md)的解释器，`EVERYDAY` 指向包含 `manifest.json` 和 `lens/raw` 的数据目录。每次实验都用新的数据集名称和输出目录。

```bash
export MILLI_VISUAL_PROFILE=realistic
settings=(--bench_name MILLI --policy_name ACT --task_name lens --ckpt_name lens-new
          --env_cfg_type milli_dual6 --action_type joint --seed 0)
bash milli xpl convert "${settings[@]}" --source "$EVERYDAY" --count 40
bash milli xpl train "${settings[@]}" --epochs 32 --batch_size 4 --chunk_size 10
bash milli xpl eval "${settings[@]}" --episodes 1 --threads 14 --out runs/lens-new
bash milli life audit runs/lens-new/eval
"$ACT_PYTHON" tools/check_xpl_replay.py runs/lens-new/eval --out runs/lens-new/replay.json
```

1. `convert` 按原始清单顺序选前 40 条 AC-One 双臂镜头装配示教，剩余 10 条保留评测。每 100 毫秒取同一时刻的三路 RGB 和实测状态，标签为该时段最后一条 50 Hz 绝对指令。此降采样保留控制目标，无法还原 50 Hz 的中间运动。转换先写 XPolicyLab 标准 HDF5，再调用官方 ACT 的 `detr/process_data.py`。验收覆盖种子、布局、全部动作与状态，以及逐相机抽样的 RGB。
2. `train` 使用上游 `ACTPolicy`、`EpisodicDataset` 和 `get_norm_stats`，由 MILLI 训练脚本控制数据划分和训练轮次。仅前 32 条参与梯度和归一化，后 8 条各取 3 个固定窗口计算归一化 L1。保存最后一轮权重、统计量和部署参数。默认每条预测 10 步，服务端时序集成后每个控制步重新推理一次。
3. `eval` 核对权重和数据清单，启动官方 `setup_policy_server.py`，运行 MILLI 原生判分并核验导出。默认第一条留出布局、完整任务时限、10 Hz、640×480、每像素 1 个采样。训练示教为每像素 4 个采样且经过视频和 JPEG 压缩。`--frames` 只用于诊断。`--episodes` 按清单顺序取前 N 个留出种子。`--plan` 指定自定义 MILLI 计划时，种子选择由计划负责。
4. `eval/report.html` 和 `eval/episodes.csv` 给出任务结果。`life audit` 用记录的动作重放物理仿真。`check_xpl_replay.py` 在 GPU 上从保存的无损观测重新推理，按顺序比较每条 14 维动作。它默认复核第一个回合，`--case` 从 0 开始。查看 `functional_status` 了解每个回合的功能判定。安全合规单独报告，不影响功能成功率和五维得分。
