# XPolicyLab 模型切换与评测入口

从 [MILLI 集成说明](../examples/xpolicylab/README.md) 完成依赖和机器人注册，在 MILLI 目录运行下列检查。[上游版本](https://github.com/XPolicyLab/XPolicyLab/tree/4973a1a674081d36e87e2840e10fa335c0a0fe4c) 包含 83 个模型和一个单独的 `demo_policy` 示例。下文统计均排除示例。

```bash
bash milli python tools/xpl_catalog.py --compatibility
bash milli python tools/check_xpl_dispatch.py
bash milli xpl inspect --policy_name DP --ckpt_name lens40
bash milli xpl eval --policy_name DP --ckpt_name lens40 --dry-run
```

首条命令打印逐模型表，链接到限制所在的上游源码行。也可用 `bash milli python tools/xpl_catalog.py --write-dir runs/xpl-audit` 保存 Markdown 和 JSON。JSON 中的 `policies.<模型名>.eval_sh` 记录评测入口、动作、环境及依据，`training_entry` 单独记录训练能力。Git 版本不匹配、所查入口或引用的辅助文件有修改或未检出时，评测结论为 `unknown`。

第二条命令对每个模型运行三份启动脚本的 `bash -n` 语法检查，将 MILLI 生成的 joint 和 ee 参数交给上游服务端解析器，并模拟公共仿真脚本向 MILLI 客户端传参。可加 `--out runs/xpl-audit/dispatch.json` 保存明细。检查不启动服务、不加载权重、不运行仿真。两种参数都能解析的模型仍可能在初始化时拒绝其中一种，或在读取观测时失败。

## 如何选择模型

以单机仿真、`MILLI`、`milli_dual6`、`joint` 和标准 RGB 加本体观测为基准。每个模型按直接运行上游 `eval.sh` 时遇到的主要条件归入一类。工具逐项审阅策略的 `eval.sh`、客户端、服务端、`deploy.yml`、`deploy.py`、`model.py` 和表中引用的辅助文件。第三方依赖、外部后端及其他下游代码仍需随权重验证。

| 评测入口 | 数量 | 如何处理 |
|---|---:|---|
| `candidate` | 45 | 未发现显式入口冲突，可从 `--policy_name` 切换并预览配置。先核对模型解释器、检查点、相机顺序、10 Hz、夹爪单位和归一化。 |
| `benchmark_locked` | 13 | 上游脚本或模型检查 benchmark，例如 [EgoVLA](https://github.com/XPolicyLab/XPolicyLab/blob/4973a1a674081d36e87e2840e10fa335c0a0fe4c/policy/EgoVLA/eval.sh#L18) 限定 SparkArena。须改造相应入口或模型。 |
| `robot_locked` | 10 | 模型检查机器人名 `arx_x5`。相同的 14 维动作宽度无法证明运动学或夹爪定义一致。 |
| `requires_ee` | 5 | Hy_Embodied_05_VLA、OpenWAM、WallX、X_VLA、X_WAM 需要末端输入或输出。用 `--action_type ee`，核对 16 维动作、基坐标系、四元数和权重。 |
| `observation_gap` | 2 | ViGAR 和 Xiaomi_Robotics_0 同时读取关节角与末端位姿，ViGAR 还读取相机外参。当前 [客户端](../link/milli_xpl.py) 按动作模式提供其中一类状态和 RGB。 |
| `special` | 8 | 需要专用客户端、任务映射、技能或其他配置。例如 Mibot_RUA 的服务端不生成动作，Being_H05 改写服务端 benchmark。先读逐模型说明。 |

动作列的 `checkpoint` 表示适配器接收动作参数，实际模态由权重决定。`joint/ee` 表示源码可见两条路径，具体机器人、检查点和环境可能进一步限制。上游部分启动脚本调用 `get_action_dim.sh` 时省略动作类型，导致默认按 joint 计算。工具会提示此风险。

训练能力与评测限制独立。30 个模型可接收标准训练位置参数，40 个需要定制命令。HWM_CogWAM、InternVLA_A1_5、ME_Dex_1_0 和 Spatial_Forcing 提供其他原生训练代码，9 个适配器仅提供评测入口。标准数据准备位置参数适用于 19 个模型。是否支持训练 MILLI 数据仍取决于格式、划分、环境和预训练资产。

## 直接运行上游 eval.sh

先按[集成说明](../examples/xpolicylab/README.md) 配置公共仿真入口、`env_cfg` 和机器人的维度注册。以下是 ACT 的十个位置参数。仅在准备好兼容的 Conda 环境和检查点后执行，`CKPT` 填入 ACT 的 `checkpoints` 下完整的训练目录名。检查 ACT 目录下的 `deploy.yml` 与训练时的动作块长度、相机顺序一致。

```bash
(
  cd ../XPolicyLab/policy/ACT
  EVAL_ENV_TYPE=sim bash eval.sh MILLI lens "${CKPT:?}" milli_dual6 joint \
    0 0 0 "${POLICY_ENV:?}" "${EVAL_ENV:?}"
)
```

三个零依次为种子、策略设备、仿真设备。第九参按表中 `policy_env` 选择。一般为 Conda 环境名，`python` 表示解释器文件，`prefix` 对应含 `bin/python` 的目录，`project` 对应含 `.venv` 的项目。斜杠表示有多个入口，`project+conda` 还需要 Conda 解析配置，`custom` 请查链接中的解析逻辑。第十参是仿真环境。配套公共 MILLI 分支使用 MILLI 的解释器，AHA_WAM 等自带客户端仍会单独激活环境。API 模型可能向外部服务发送观测，使用前请核对数据权限。

`bash milli xpl eval` 直接构造上游服务端参数，允许用 `--python` 或 `--profiles` 指定环境和启动命令。该路径可避开一部分 shell 环境约束，模型内部检查、权重格式和观测需求仍然适用。DP 的原始服务端固定 CUDA，CPU 运行使用 MILLI 的 `--device cpu`。
