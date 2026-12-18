"""Direct XPolicyLab eval.sh audit. Static evidence only, scoped to xpl_catalog.REVIEWED."""
from collections import Counter
import hashlib
from pathlib import Path

FILES = {"E": "eval.sh", "C": "setup_eval_env_client.sh", "S": "setup_eval_policy_server.sh",
         "M": "model.py", "D": "deploy.yml", "P": "deploy.py"}

# Each row names the relevant action contract, upstream source lines and any special conditions.
# E/C/S/M refer to the files above. References to delegated checks use policy-relative paths.
BENCHMARK = {
    "CloudRobo_WM": ("joint", "C21 M92", "仿真限 RoboTwin / arx_x5。推理和训练使用不同环境。"),
    "EgoVLA": ("joint", "E18 E21", "SparkArena / tianji_marvin_wuji。"),
    "Era0": ("ee", "C13 M138", "RoboDojo / arx_x5，自带仿真入口。"),
    "Evo_1": ("joint", "M88", "RoboTwin / arx_x5 或 aloha_agilex。"),
    "GO_3_Nano_preview": ("joint", "E36", "RoboTwin。"),
    "MotuBrain2_0": ("joint/ee", "M16", "仅 RoboDojo / arx_x5 / joint 或 RoboTwin / aloha_agilex / ee。"),
    "PICA_WAM": ("joint", "S21 M132 _adapter_base.py:79", "RoboTwin，默认 aloha_agilex。"),
    "Q0_Preview": ("joint", "S6", "RoboDojo / arx_x5，另需外部 API。"),
    "Rex_M1_preview": ("ee", "M86 M98 M199", "仅 RoboDojo 或 RoboDojo_real 有末端坐标转换。"),
    "UniWAM": ("joint", "C37 M102 S18", "仿真限 RoboTwin / aloha_agilex，需 UNIWAM_WAN_PATH 和 UNIWAM_VLM_PATH。"),
    "VPP2": ("ee", "S18 launch_policy.py:12", "RoboDojo / arx_x5，可用 VPP2_BUNDLE 和 VPP2_WAN_ROOT 指定资源。"),
    "WorldLA": ("joint", "C19 C35 M111", "仿真限 RoboTwin / arx_x5。"),
    "Xiaomi_Robotics_1": ("ee", "M82 M94 M195", "仅 RoboDojo 或 RoboDojo_real 有末端坐标转换。"),
}

# Literal robot-name guards, distinct from checks for two six-joint arms plus grippers.
ROBOT = {
    "Awomo05": "M229", "KinRT": "M17 M75", "Liber_0_lite": "M46 S29",
    "Liber_0_preview": "M6 M15 S29 S30", "ME_Dex_1_0": "M47", "MWA_Phoenix": "M22",
    "MachEmbodied-U0": "M32", "Meituan_Robotics_0": "M116",
    "OpenDM": "M171", "SimpleMemVLA": "M23 M48",
}

OBSERVATION = {
    "ViGAR": ("joint", "M98 M288 M294", "同时读取头部相机外参、末端位姿和关节角。"),
    "Xiaomi_Robotics_0": ("joint/ee", "M270 M279 M335 M402", "两种输出模式都要求同时读取末端位姿和关节角。"),
}

SPECIAL = {
    "Being_H05": ("joint", "S81 S82 M68", "服务端把 bench_name 改写为 robodojo_posttrain，MILLI 只传给 data_project_name。"),
    "GPT_6_Astra_Direct_EEF": ("ee", "C112 inspect/model.py:31", "RoboDojo 客户端和 API 生成动作，服务端 get_action 抛错。"),
    "JoyAI_VL": ("joint", "M14 roboshell/server/bridge.py:73", "外部智能体依赖 RoboDojo 任务文件和 X5 资产。"),
    "Mibot_RUA": ("joint", "M23", "动作由 RoboDojo 客户端 deploy.py 生成，服务端 get_action 抛错。"),
    "MM_ABC": ("joint", "M1 M52", "检查点定义移动机器人的动作布局，需适配固定双臂。"),
    "PhysicalRSI": ("skill", "E4 E5 M3", "RoboDojo 技能模型，需 PHYSICALRSI_AGENT_API_KEY 和 PHYSICALRSI_SKILL_CONFIG。"),
    "PrismWAM": ("joint", "S11 PrismWAM/src/prismwam/integrations/xpolicylab.py:46",
                 "需另选匹配权重的 recipe，检查深度输入。"),
    "Spirit_v15": ("task", "M368 M551 M789", "按 TASK_INFO 选择机器人和动作，须适配任务映射，避免回退到其他任务。"),
}

EE = {
    "Hy_Embodied_05_VLA": ("M19 M171", "发布的双臂权重使用 16 维末端状态。"),
    "OpenWAM": ("M184", "核对双臂末端坐标系。"),
    "WallX": ("M86", "核对双臂末端坐标系。"),
    "X_VLA": ("M336", "核对双臂末端坐标系。"),
    "X_WAM": ("M152", "核对双臂末端坐标系。"),
}

# No benchmark or robot-name restriction identified in the reviewed entry points.
# "checkpoint" denotes forwarding the requested action; it is not a promise of both modes.
CANDIDATE = {
    "A1": ("joint/ee", "M471", ""),
    "ACT": ("checkpoint", "M19 S29 S34", "直接传检查点完整目录名，核对 deploy.yml 的相机顺序与 chunk_size。"),
    "AHA_WAM": ("joint", "M148 C78 C97", "客户端单独激活 Conda 并调用 eval_policy.sh。"),
    "Abot_M0": ("joint", "M159 M275", "检查关节归一化和二值夹爪。"),
    "DP": ("checkpoint", "M26 M61 D11", "服务端固定 CUDA，默认批量调用。CPU 推理需使用 MILLI 的 DP 入口。"),
    "Dexbotic_DM0": ("checkpoint", "M129", ""),
    "Dexora_1B": ("joint", "M83 S27", "检查 DEXORA_ROOT 和外部检查点。"),
    "Discrete_Forcing": ("joint", "M35 M38 M62", "双臂各 6+1 维，50 步动作配置。"),
    "DreamZero": ("checkpoint", "M208", ""),
    "EWAM": ("joint", "M235", ""),
    "EventVLA": ("joint", "M126", ""),
    "FastWAM": ("checkpoint", "M66 M116", "检查 joint_action 布局。"),
    "G05": ("joint", "S68", ""),
    "GO1": ("checkpoint", "M174", "核对 ctrl_freq。"),
    "GR00T_N17": ("joint", "M288", "核对相对动作与归一化配置。"),
    "GalaxeaVLA": ("joint", "S67", ""),
    "GigaWorldPolicy": ("joint/ee", "M189", ""),
    "HWM_CogWAM": ("joint", "S96 S97 CogWAM/cogwam/eval/robodojo_policy.py:293",
                   "需 CogWAM 后端、COGWAM_BASE_VLM 和 COGWAM_DINO_MODEL。"),
    "H_RDT": ("joint", "M103", ""),
    "InternVLA_A1": ("joint", "M221", ""),
    "InternVLA_A1_5": ("joint", "M245", "需匹配 stats_key。"),
    "InternW0_delta": ("joint", "_adapter_base.py:79", "校验双臂各 6+1 维，检查默认 RoboDojo 权重和统计。"),
    "LDA_1B": ("checkpoint", "M627", "动作宽度必须匹配检查点。"),
    "LingBot_VA": ("joint", "M29 M231", "内部动作转换为 14 维关节。"),
    "LingBot_VLA": ("checkpoint", "M287 S42", "检查 QWEN25_PATH。"),
    "ME_Brain_1": ("checkpoint", "M77 M96", "asset_id 默认 arx_x5_sim，核对统计。"),
    "Mem_0": ("joint", "M96", "发布的双臂权重使用关节动作。"),
    "MoPA": ("joint", "M14 M20", "支持查询其他机器人维度，移动底盘检查点需另换。"),
    "MolmoAct2": ("joint", "M265 M288", "仅连续绝对动作。"),
    "OpenVLA_OFT": ("checkpoint", "M408", ""),
    "PatchWAM": ("joint", "M53", ""),
    "Pi_0": ("checkpoint", "M92", "检查 openpi 配方和统计。"),
    "Pi_05": ("checkpoint", "M92", "检查 openpi 配方和统计。"),
    "Pi_0_Fast": ("checkpoint", "M92", "检查 FAST 编码和统计。"),
    "RDT_1B": ("joint", "M118", ""),
    "RISE": ("joint", "M36", ""),
    "ResWAM": ("joint", "M41", "需绝对关节目标。"),
    "SANA_Robot": ("joint/ee", "M40 M96 M130", "逐步回传观测，须执行完整动作块，检查 robot_root_poses。"),
    "Simate_beta": ("joint", "M26", ""),
    "SmolVLA": ("joint", "M148", ""),
    "Spark_0": ("joint/ee", "E33 M447 M468 D27 D34", "拆分组件限定 SparkArena。同机检查点需核对机器人描述、相机外参、历史状态及触觉输入。"),
    "Spatial_Forcing": ("checkpoint", "M95", ""),
    "StarVLA": ("joint", "M79 M115 C31", "核对 unnorm_key，保留标准客户端路径。"),
    "TinyVLA": ("checkpoint", "M26 D21", "默认仅读取两路腕部相机。"),
    "WorldScape_Policy_2": ("joint", "S45", ""),
}

# Policy environment selector (argument nine of eval.sh), not the simulator environment.
ENVIRONMENTS = {
    "project": {"GalaxeaVLA", "GPT_6_Astra_Direct_EEF", "KinRT"},
    "project+conda": {"Hy_Embodied_05_VLA", "ME_Brain_1", "Pi_0", "Pi_05", "Pi_0_Fast", "Spatial_Forcing"},
    "project/conda": {"GR00T_N17", "MolmoAct2", "Spirit_v15"},
    "prefix": {"Liber_0_lite", "Liber_0_preview"},
    "prefix/conda": {"CloudRobo_WM", "EWAM", "GO_3_Nano_preview", "ME_Dex_1_0", "Meituan_Robotics_0",
                     "MM_ABC", "MoPA", "Mibot_RUA", "OpenWAM", "ResWAM", "Simate_beta", "ViGAR"},
    "python/conda": {"MachEmbodied-U0"},
    "custom": {"Era0", "EgoVLA", "G05", "JoyAI_VL", "PhysicalRSI", "PrismWAM",
               "Q0_Preview", "StarVLA", "WorldLA"},
}

GROUPS = {
    "benchmark_locked": BENCHMARK,
    "robot_locked": {name: ("joint", refs, "仅 arx_x5。" + (
        "检查 LIBER0_MODEL_PATH。" if name == "Liber_0_lite" else
        "检查 LIBER0_MODEL_PATH 和 LIBER0_CONTEXT_PATH。" if name == "Liber_0_preview" else ""))
        for name, refs in ROBOT.items()},
    "special": SPECIAL,
    "observation_gap": OBSERVATION,
    "requires_ee": {name: ("ee", refs, note) for name, (refs, note) in EE.items()},
    "candidate": CANDIDATE,
    "demo": {"demo_policy": ("joint/ee", "M45", "固定动作示例。")},
}


def references(name):
    for group in GROUPS.values():
        if name in group:
            for ref in group[name][1].split():
                filename, line = ref.split(":") if ":" in ref else (FILES[ref[0]], ref[1:])
                yield filename, int(line)


def blob_id(raw):
    return hashlib.sha1(b"blob %d\0" % len(raw) + raw).hexdigest()


def direct_eval(folder, tracked, reviewed):
    """Return the audit only if every reviewed entry and cited helper matches its Git blob."""
    name = folder.name
    status = next((key for key, group in GROUPS.items() if name in group), None)
    if not reviewed or not status:
        return dict(status="unknown", reason="unreviewed")
    refs = list(references(name))
    required = set(FILES.values()) | {file for file, _ in refs}
    expected = {file: tracked.get(name, {}).get(file) for file in required}
    if name == "Liber_0_preview":
        # The robot check lives in the base class.
        expected["../Liber_0_lite/model.py"] = tracked.get("Liber_0_lite", {}).get("model.py")
    changed = sorted(file for file, digest in expected.items() if not (folder / file).is_file()
                     or blob_id((folder / file).read_bytes()) != digest)
    if changed:
        return dict(status="unknown", reason="missing_or_modified", files=changed)
    action, _, notes = GROUPS[status][name]
    launcher = (folder / FILES["S"]).read_text().splitlines()
    # get_action_dim.sh defaults to joint when a launcher omits its third argument.
    for index, line in enumerate(launcher, 1):
        if "get_action_dim.sh" in line and "action_type" not in line and action in ("ee", "joint/ee", "checkpoint"):
            refs.append((FILES["S"], index))
            notes += " 直接启动时维度脚本默认 joint，使用 ee 要核对 16 维。"
            break
    env = next((key for key, group in ENVIRONMENTS.items() if name in group), "conda")
    return dict(status=status, action=action, policy_env=env, notes=notes.strip(),
                evidence=[dict(file=file, line=line) for file, line in refs])


def summarize(policies):
    real = [p for name, p in policies.items() if name != "demo_policy"]
    return dict(models=len(real),
                eval_sh=dict(Counter(p["eval_sh"]["status"] for p in real)),
                policy_env=dict(Counter(p["eval_sh"].get("policy_env", "unknown") for p in real)),
                training=dict(Counter(p["training_entry"] for p in real)))


def table(report):
    counts = report["counts"]["compatibility"]
    lines = ["## MILLI / milli_dual6 / joint · eval.sh",
             "", f"静态审阅 {report['revision'] or 'unknown'}，共 {counts['models']} 个模型，不含示例。",
             "candidate 仅表示未发现显式限制，仍须核对检查点、环境与动作语义。", "",
             "| 模型 | 仿真入口 | 动作 | 策略环境 | 训练入口 | 依据 | 备注 |",
             "|---|---|---|---|---|---|---|"]
    for name, p in report["policies"].items():
        if name == "demo_policy":
            continue
        entry = p["eval_sh"]
        base = f"https://github.com/XPolicyLab/XPolicyLab/blob/{report['revision']}/policy/{name}"
        refs = " ".join(f"[{Path(ref['file']).name}:{ref['line']}]({base}/{ref['file']}#L{ref['line']})"
                        for ref in entry.get("evidence", ()))
        env = entry.get("policy_env", "unknown")
        if env != "unknown":
            env = f"[{env}]({base}/setup_eval_policy_server.sh)"
        cells = [name, entry["status"], entry.get("action", "—"), env, p["training_entry"],
                 refs, entry.get("notes", entry.get("reason", ""))]
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"
