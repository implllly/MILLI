# 用 LeRobot ACT 评测 AC-One 的 RJ45 插接

这个示例支持 AC-One 在随机 RJ45 工位向五号口插接。训练和两个评测入口使用同一份 LeRobot ACT 权重。MILLI 使用独立的 Python 进程，原有安装不需要 PyTorch。

## 准备环境

在 MILLI 仓库根目录操作。先按项目说明完成含 RGB 的安装。下面给出 Linux、Python 3.10 和 NVIDIA GPU 的示例。另建 LeRobot 环境，或直接使用已装好这些依赖的解释器。首次训练需要可用的 ResNet-18 ImageNet 权重缓存或网络连接。

```bash
uv venv .venv-lerobot --python 3.10
source .venv-lerobot/bin/activate
uv pip install lerobot==0.4.4 gymnasium==1.2.1 torch==2.8.0 torchvision==0.23.0 \
  datasets==4.1.1 av==15.1.0 draccus==0.10.0 pyyaml-include==1.4.1
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
export MILLI_VISUAL_PROFILE=realistic
```

## 训练

`DATA` 指向已有的 LeRobotDataset v3.0 数据目录，内含 `meta/info.json`、`data/` 与 `videos/`。本例要求 30 FPS、三路 640×480 RGB 和 14 维绝对关节指令。按 `head`、`left_wrist`、`right_wrist` 读取 `observation.images.*`。状态和动作均先左后右，每侧为六关节与一个 Type-2 夹爪电机角，单位为弧度。仿真只执行布局指定手臂的动作，另一臂按示范的 PARK 姿态编码。

```bash
export DATA=/path/to/dataset
bash examples/lerobot/train.sh "$DATA" "$PWD/runs/act"
export CKPT="$PWD/runs/act/checkpoints/000300/pretrained_model"
```

训练脚本使用官方训练入口、batch size 8 和长度 30 的动作序列，每 100 步保存一次，共 300 步。这个短训练用于检查整个流程。数据和模型均不上传。推理需要保留检查点中的预处理、反归一化参数和模型配置。

## 由 MILLI 评测 ACT

```bash
bash milli eval --policy lerobot --checkpoint "$CKPT" \
  --lerobot-python "$(command -v python)" --plan examples/lerobot/rj45.json \
  --out runs/act-native --video-renderer mujoco --video-width 640 --video-fps 10
bash milli verify-export runs/act-native
```

查看 `report.html`、`evaluation.json` 和 `episodes.csv`。命令会核对模型输入输出维数，把模型权重文件的 SHA-256 记入评测计划。示例使用种子 1000、ready 姿态和 15 秒完整预算，可复制计划并增加其他种子。一个工位的分数不能代表 63 项综合成绩。

MILLI 的 RJ45 支持 50 Hz 控制。每 40 个仿真控制步对齐一次三路机载曝光，策略根据最新图像和实测关节重新预测。动作第 0 行对应当前状态，PCHIP 在每个控制步末时刻取值，40 步需要覆盖训练序列的第 0 至 24 行。策略只读取机载图和关节状态。传给原生引擎的夹爪总开口为 `(0.1 - motor_rad) × 0.088 / 3.5` 米。每次推理的执行长度和限位裁剪数写入 `records/logs/`。

## 由 LeRobot 驱动 MILLI

```bash
lerobot-eval --env.discover_packages_path=milli_lerobot.plugin \
  --env.type=milli --env.task=rj45 --env.stride=50 --env.render_threads=12 \
  --eval.batch_size=1 --eval.n_episodes=1 --seed=1000 \
  --policy.path="$CKPT" --output_dir="$PWD/runs/act-gym"
```

也可用 `python -m milli_lerobot.eval` 替换首行的命令和插件参数。插件由本地路径加载，无需修改 LeRobot 源码。使用同步向量环境。每个 Gymnasium 实例启动一个独立 MILLI 进程，调用 `close()` 时释放。

每个 Gym 步接收一条目标，累计到第 n 步时执行 `round(n × 50 / 30)` 次原生控制，步内线性过渡。默认 450 个 Gym 步覆盖 750 个控制步。示例按每 50 个控制步一次曝光，匹配 ACT 每 30 条动作更新的节奏，中间返回上次曝光。去掉 `--env.stride` 可逐控制步渲染。该入口把回合末的 MILLI 原生 strict 返回为 `is_success` 和稀疏奖励，统计见 `eval_info.json`。原生入口另有 Protocol v2 评测与证据校验。两条路径重规划频率和插值方式不同，不能将结果合并为独立样本。

## 自检

```bash
bash milli python -m unittest -v milli_lerobot.test_bridge
```

检查左右手、夹爪单位、动作时序、越界处理和进程通信。仅做接口联调时，可在原生计划的某一项加入 `"frames": 41`，或使用 LeRobot 的 `--env.episode_length=3`。短测单独报告。
