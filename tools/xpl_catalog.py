"""Inspect XPolicyLab entry points without importing policies or executing their scripts."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import subprocess

if __package__:
    from . import xpl_compat
else:
    import xpl_compat

DEFAULT_XPL = Path(__file__).resolve().parents[2] / "XPolicyLab"
REVIEWED = "4973a1a674081d36e87e2840e10fa335c0a0fe4c"

# Native training code without the top-level XPolicyLab train.sh interface.
ALTERNATE = {
    "HWM_CogWAM": ["CogWAM/scripts/train_multi_node.sh", "CogWAM/cogwam/training/train.py"],
    "InternVLA_A1_5": ["internvla_a1_5/launch/internvla_a15_finetune_robotwin.sh",
                       "internvla_a1_5/launch/internvla_a15_pretrain.sh"],
    "ME_Dex_1_0": ["training/train.py"],
    "Spatial_Forcing": ["open_sf/scripts/train_align.py"],
}

# Each audited entry cites a line in process_data.sh and train.sh, in that order.
# s/a accept MILLI positional arguments. a/c need custom setup. x is a stub.
STATUS = {"s": "standard", "a": "custom", "c": "custom", "x": "stub"}
REVIEW = {
    "A1": ("s37", "s24", "RoboDojo HDF5 转 LeRobot v2.1。第 5–8 参可设条数、任务目录、帧率和输出目录。相机键需映射。默认 30 Hz，若 HDF5 中有 frequency 则以它为准。"),
    "ACT": ("s8", "s26", "上游训练参数固定。MILLI 提供独立训练器。"),
    "AHA_WAM": ("", "a148", "需 LeRobot v2.1、AHA_WAM_TRAIN_DATASET_DIR、DIFFSYNTH_MODEL_BASE_PATH 和文本缓存。仅 joint。"),
    "Abot_M0": ("", "s5", "训练转交 abot_m0/train.sh，读 LeRobot v2.1。默认 RoboDojo 数据，须同时指定 ABOT_DATA_ROOT 与 ABOT_DATASET_REPO，检查点在子目录。"),
    "Awomo05": ("c54", "c63", "固定 RoboDojo/arx_x5/joint 和 100 条数据。需 AWOMO_DATA_ROOT，训练要求 4 节点各 8 卡。"),
    "Being_H05": ("a69", "a118", "仅链接 LeRobot v2.1，需 LEROBOT_DATA_PATH、BEINGH_MLLM_PATH、BEINGH_EXPERT_PATH、BEINGH_RESUME_PATH 和 joint。"),
    "CloudRobo_WM": ("c15", "c4", "仅 RoboTwin/arx_x5/joint，转换需 --data-root 和 --bundle-root。上游训练走昇腾 NPU。"),
    "DP": ("s9", "s46", "转换生成 Zarr，可选第 5 参 expert_data_num。训练默认 W&B 在线，离线须覆盖 Hydra logging.mode。"),
    "Dexbotic_DM0": ("a107", "s93", "需 DM0_RAW_DATA_ROOT。转换为 Dexdata 并注册数据源，训练还需预训练权重。"),
    "Dexora_1B": ("", "", "适配层仅加载外部训练的 Dexora 检查点。MILLI 图像应使用 RGB 输入。"),
    "Discrete_Forcing": ("c10", "c26", "限 RoboTwin/joint，需 DF_DATA_ROOT 与预处理好的 clean 数据，训练用 Accelerate。"),
    "DreamZero": ("s35", "a186", "MILLI 绑定 LeRobot v3.0 训练划分和原生 14 维动作。上游训练需 LEROBOT_DATA_PATH 以免回退到 RoboDojo。"),
    "EWAM": ("c24", "c68", "RoboTwin 或 RoboDojo 的 14 维 joint 训练配置，需预训练检查点。"),
    "EgoVLA": ("c49", "c249", "限 SparkArena/egovla/tianji_marvin_wuji/joint。训练硬性检查 8 张 A800。"),
    "Era0": ("c9", "c23", "限 RoboDojo/arx_x5/ee。转换执行需 --run，训练从 ERA0_TRAIN_CHECKPOINT 初始化。"),
    "EventVLA": ("c40", "c96", "转换下载既定 Hugging Face 数据，忽略条数。训练前三参为 data_mix、memory_ablation_mode、keyframe_memory_policy。"),
    "Evo_1": ("c25", "c54", "限 RoboTwin、arx_x5 或 aloha_agilex、14 维 joint。转换须附 task=数据目录，读 LeRobot v2.1。"),
    "FastWAM": ("", "s115", "需准备 LeRobot v2.1、文本嵌入和模型资源，训练第 7 参可指定卡数。seed 不大于 0 时实际使用 1。"),
    "G05": ("", "c140", "指定 RoboDojo/joint 配置，需 ROBODOJO_LEROBOT_V30_ROOT。可选 G05_TRAIN_MODE。"),
    "GO1": ("s35", "s107", "转 LeRobot，需映射相机字段。第 5–8 参分别可设条数、任务目录、帧率、输出目录。默认数据 30 Hz、训练 25 Hz，需同步第 7 参与 CTRL_FREQ。"),
    "GO_3_Nano_preview": ("c21", "c28", "限 RoboTwin/joint。转换需 SFT_JSONL_PATH、SFT_DATA_ROOT，训练支持指定 config.py。"),
    "GPT_6_Astra_Direct_EEF": ("", "", "仅评测，调用外部 API 输出末端动作。没有本地训练或检查点。"),
    "GR00T_N17": ("a177", "s92", "MILLI 单独创建 v2.1 元数据与 milli_dual6_config.py。需 GR00T 专用环境计算统计。"),
    "GalaxeaVLA": ("", "a142", "设置 GALAXEA_DATASET_DIR 指向 LeRobot v3.0，需真实语言指令。训练只支持 joint。"),
    "GigaWorldPolicy": ("a82", "a164", "HDF5 转 LeRobot v2.1 或链接 GIGAWORLD_SOURCE_DATA_DIR。会覆盖目标目录，需 GIGAWORLD_PRETRAINED_PATH 和 T5 缓存。"),
    "HWM_CogWAM": ("", "", "仅评测。原生多机训练代码随仓库提供，未接通 XPolicyLab。推理还需另启 CogWAM 后端。"),
    "H_RDT": ("", "c98", "须用独立 profile 隔离全任务统计。直接读取 HRDT_SOURCE_ROOT 下 RoboDojo HDF5，预先生成语言指令和嵌入。第 7 参可传预训练骨干。"),
    "Hy_Embodied_05_VLA": ("c38", "c57", "转换参数为 manifest_csv、hdf5_dir、output_pkl，可加降采样倍数和分块长度。训练参数透传给 Hy-VLA。"),
    "InternVLA_A1": ("", "s41", "需 LeRobot v3.0 repo id，默认先生成对应动作模式的外部归一化统计。"),
    "InternVLA_A1_5": ("", "", "适配层仅推理。子目录保留原生微调和预训练脚本，需自行对接数据、权重和 stats_key。"),
    "InternW0_delta": ("c112", "c119", "限 RoboDojo/arx_x5/joint，需生成文本缓存。训练第 7 参可指定卡数。"),
    "JoyAI_VL": ("", "", "仅评测，依赖 JoyAI-VL 外部 API。训练与权重尚未发布。"),
    "KinRT": ("c53", "c116", "限 RoboDojo/arx_x5/joint 和 LeRobot v3.0，训练需 OPENPI_BASE_CHECKPOINT 与 kinrt_full_robodojo 配置。"),
    "LDA_1B": ("c39", "s78", "读取 LDA_LEROBOT_ROOT 下 LeRobot v2.1 数据，仅生成模态元数据。第 5 参必填  source_repo_id。"),
    "Liber_0_lite": ("c7", "c7", "RoboDojo/arx_x5/joint，预检需 --dataset、--checkpoint。按配置匹配有效批量与多卡参数。"),
    "Liber_0_preview": ("c7", "c7", "共用 Liber_0_lite 训练模块。提供 --dataset、--checkpoint，输入为 arx_x5 的四宫格图像及 32 步关节动作。"),
    "LingBot_VA": ("a52", "a53", "在 LeRobot v2.1 上生成潜变量，需 LINGBOT_VA_BASE_MODEL_PATH。训练依赖潜变量与嵌入文件。"),
    "LingBot_VLA": ("x22", "a68", "转换仅打印上游准备说明，条数参数不生效。MILLI 使用 LeRobot v2.1，单独生成训练集的关节与夹爪统计。"),
    "ME_Brain_1": ("c22", "c97", "限 arx_x5/joint。LeRobot 须有世界模型监督字段及 25 FPS 数据。FOCUS_VLWA_STAGE 可选 joint 或 frozen。"),
    "ME_Dex_1_0": ("", "", "README 提供原生 training.train 模块，使用 training/configs/clean50_uni.yaml。须另核对触觉输入与拓扑。"),
    "MM_ABC": ("c28", "c46", "固定移动机器人 m92uw/joint，使用移动平台专用格式，单机与多机脚本分开。"),
    "MWA_Phoenix": ("c5", "c12", "需 RoboTwin 的 50 Hz LeRobot v2.1 数据，指定 --data 与 --text-cache。训练需 --init 预训练权重。"),
    "MachEmbodied-U0": ("c33", "c70", "限 RoboDojo/arx_x5/joint。仅链接现有 LeRobot v3 数据，需 ME_U0_ROBODOJO_DATA_ROOT、预训练权重及 LEAP 资源。"),
    "Meituan_Robotics_0": ("c16", "c21", "脚本强制 RoboDojo/arx_x5/joint。需针对 MILLI 重做机器人与数据配置。"),
    "Mem_0": ("s38", "s316", "HDF5 转专用 LeRobot 数据。训练第 7 参选 execution、planning 或 both，规划还需独立语言模型与训练环境。"),
    "Mibot_RUA": ("", "", "仅评测，通过外部 API 和机器人 SDK 生成动作，无本地训练。"),
    "MoPA": ("c9", "c37", "面向移动机器人 m92uw 的 joint 数据，转换传 --source，训练设 MOPA_BASE_VLM。"),
    "MolmoAct2": ("", "", "仅评测，使用已转换的 Transformers 连续动作检查点。"),
    "MotuBrain2_0": ("", "", "仅评测，预设 RoboDojo/arx_x5/joint 或 RoboTwin/aloha_agilex/ee。"),
    "OpenDM": ("c13", "c19", "RoboDojo/arx_x5/joint。用 --source 指定 LeRobot v3.0 或 v2.1，生成 JSONL 引用原视频。默认 25 Hz。"),
    "OpenVLA_OFT": ("", "a29", "需 ALOHA 格式 TFDS 数据，无法直接使用 MILLI HDF5。"),
    "OpenWAM": ("c46", "c85", "仅 ee。转换脚本下载官方资源。训练可指定 OPENWAM_DATASET_DIR 下的 RoboDojo HDF5。"),
    "PICA_WAM": ("c83", "c129", "限 RoboTwin/aloha_agilex/joint。转换第 5 参是 GPU 列表，用于生成文本缓存。"),
    "PatchWAM": ("c30", "c42", "限 RoboTwin/joint。转换只链接 PATCHWAM_DATASET_DIR 指向的 RoboTwin 2.0 HDF5，训练使用 C2R 配方。"),
    "PhysicalRSI": ("", "", "README 明确仅提供评测流程，未接入训练。"),
    "Pi_0": ("s34", "s42", "RoboDojo 数据转 LeRobot，需配置 openpi 和 uv，核对训练配置及归一化统计。默认 arx-x5 配方，训练带 --overwrite。"),
    "Pi_05": ("s29", "s44", "转换第 5 参可用条数或任务目录。需 LeRobot、openpi 基础权重及匹配的动作归一化。默认 arx-x5 配方，训练带 --overwrite。"),
    "Pi_0_Fast": ("s29", "s43", "转换第 5、6 参可设条数与原任务目录。训练使用 uv，核对 FAST 动作编码与统计。默认 arx-x5 配方，训练带 --overwrite。"),
    "PrismWAM": ("c11", "c52", "转换需附子命令，训练须附 RECIPE 和 stage1_depth 或 stage2_joint，仅支持 RoboDojo 或 RoboTwin。"),
    "Q0_Preview": ("", "", "外部模型 API 与运行时资源驱动，无本地训练和策略检查点。"),
    "RDT_1B": ("a164", "s73", "链接 HDF5 并预编码 T5 语言向量，需配置原始数据路径与编码环境。训练使用 DeepSpeed。"),
    "RISE": ("a60", "s204", "LeRobot v2.1 数据上计算统计，配置 RISE_RAW_DATASET。训练第 7 参可选 advantage、policy、all。"),
    "ResWAM": ("c26", "c34", "限 RoboDojo/arx_x5/joint。转换第 5 参为策略环境。两阶段训练中 seed 只命名目录，实际种子固定。"),
    "Rex_M1_preview": ("c117", "c144", "限 RoboDojo，准备历史缩略图，模型输出末端增量。不能用 joint 标签代替末端动作。"),
    "SANA_Robot": ("c37", "c59", "需 RoboDojo LeRobot v3.0。SANA_ROBOT_LATENTS=1 时另建潜变量，训练依赖 VAE 与文本编码器。须覆盖 SANA_ROBOT_LEROBOT_DIR。"),
    "Simate_beta": ("c4", "c11", "固定 RoboDojo/arx_x5/joint，使用 SiMate 专用训练数据，转换可加 --verify。"),
    "SimpleMemVLA": ("", "", "仅评测，针对 RoboDojo/arx_x5/joint 的视频记忆模型。"),
    "SmolVLA": ("", "a37", "MILLI 用 LeRobot CLI 绑定本地 v3.0、关闭上传，须提供 MILLI_SMOLVLA_BASE。原脚本设置 SMOVLA_REPO_ID，需 14 维状态及三相机 LeRobot 数据。默认 batch_size=512、100000 步。默认解析为 RoboDojo 数据集。"),
    "Spark_0": ("c63", "c1117", "只转换 ee 数据，训练第 7 参或 SPARK_0_TRAIN_CONFIG 指定 YAML，需机器人专用相机与动作配置。"),
    "Spatial_Forcing": ("", "", "顶层只封装推理，训练按上游配方。仓库含原生对齐训练脚本。"),
    "Spirit_v15": ("a73", "a37", "需 SPIRIT_RAW_DATA_ROOT 和 SPIRIT_PRETRAINED_PATH，转换时也要加载预训练资源。"),
    "StarVLA": ("c48", "s82", "内层 convert_xpolicy_to_lerobot3.py 第 261 行限定 arx_x5/joint。需适配 MILLI 导入器，训练默认启用在线 W&B。"),
    "TinyVLA": ("s77", "s61", "消费 RoboDojo HDF5，可附条数与原始任务目录。DeepSpeed 默认使用端口 29600。缺少本地 VLM 权重时会下载。"),
    "UniWAM": ("c46", "c68", "限 RoboTwin/aloha_agilex/joint。转换第 5 参指向已处理的数据目录，脚本仅链接。"),
    "VPP2": ("c8", "c11", "使用 convert、prepare 子命令处理 ee LeRobot v3.0。训练走 key=value 覆盖参数，需要单独配置批量和输出路径。"),
    "ViGAR": ("c21", "c42", "下载固定 RoboTwin 分段数据和基础权重，需 8 个 GPU 编号。seed 只影响输出目录。"),
    "WallX": ("c46", "c145", "下载末端动作数据和标注，需 Wall-X 训练版本。以 WALLX_STAGE 选择 memory、refiner 两阶段。"),
    "WorldLA": ("c17", "c40", "限 RoboTwin/arx_x5/joint。需 WORLDLA_REPRO_ROOT 复现包、官方数据、初始化权重和分词器。"),
    "WorldScape_Policy_2": ("c92", "c123", "使用 RoboTwin 2.0 LeRobot 数据，需 LEROBOT_DATA_PATH 和统计文件，训练仅 14 维 joint。"),
    "X_VLA": ("", "a31", "需上游专用数据布局和 XVLA_MODEL_PATH 预训练权重。核对导出检查点所需的配置。"),
    "X_WAM": ("c92", "c114", "使用 RoboDojo HDF5 生成专用元数据和视频，训练仅支持 ee。第 7 参可指定卡数。"),
    "Xiaomi_Robotics_0": ("a151", "a74", "需 XR0_RAW_DATA_ROOT。转换为 XR-0 JSON 和视频，训练前先转换预训练权重。"),
    "Xiaomi_Robotics_1": ("c110", "c147", "受支持的基准和机器人有限，模型输出末端增量，不能直接消费 MILLI 的关节目标。"),
    "demo_policy": ("x15", "x23", "示例只打印提示，服务输出固定动作。"),
}


def git(xpl, *args):
    try:
        return subprocess.check_output(["git", "-C", str(xpl), *args], text=True,
                                       stderr=subprocess.DEVNULL).rstrip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return ""


def script(path, ref, expected):
    if not path.is_file():
        return ("unknown" if expected else "missing"), {"present": False, "tracked": bool(expected)}
    raw = path.read_bytes()
    blob = xpl_compat.blob_id(raw)
    evidence = dict(present=True, sha256=hashlib.sha256(raw).hexdigest())
    if not ref or blob != expected:
        return "unknown", evidence
    line = int(ref[1:])
    evidence.update(line=line, code=raw.decode().splitlines()[line - 1].strip())
    return STATUS[ref[0]], evidence


def catalog(xpl=DEFAULT_XPL):
    """Return a JSON-safe static inventory. A shell entry is not a successful MILLI run."""
    xpl = Path(xpl).resolve()
    root = xpl / "policy"
    if not root.is_dir():
        raise FileNotFoundError(root)
    revision = git(xpl, "rev-parse", "HEAD")
    # Read the local tree only. Never fetch missing blobs in a sparse checkout.
    tracked = {}
    nested = {}
    cited = {name: {src for src, _ in xpl_compat.references(name)} for name in REVIEW}
    for line in git(xpl, "ls-tree", "-r", "HEAD:policy").splitlines():
        key, path = line.split("\t", 1)
        if "/" in path:
            name, filename = path.split("/", 1)
            if "/" in filename:
                nested.setdefault(name, set()).add(filename.split("/", 1)[0])
                if filename not in ALTERNATE.get(name, []) and filename not in cited.get(name, ()):
                    continue
            tracked.setdefault(name, {})[filename] = key.split()[2]
    names = set(tracked) | {p.name for p in root.iterdir()
                            if p.is_dir() and not p.name.startswith((".", "_"))}
    policies = {}
    for name in sorted(names):
        folder = root / name
        review = REVIEW.get(name) if revision == REVIEWED else None
        data_ref, train_ref, notes = review or ("", "", "当前版本未经审阅，需核对入口。")
        row = {}
        evidence = {}
        standard = {}
        for stage, ref in (("process_data", data_ref), ("train", train_ref)):
            filename = stage + ".sh"
            row[stage], evidence[stage] = script(folder / filename, ref, tracked.get(name, {}).get(filename))
            standard[stage] = row[stage] in ("standard", "custom") and ref.startswith(("s", "a"))
        if "unknown" in row.values():
            notes = "脚本未检出、已修改或版本未经审阅，请检查本地文件。"
        model = folder / "model.py"
        lines = model.read_text().splitlines() if model.is_file() else []
        model_line = next((i for i, s in enumerate(lines, 1) if re.match(r"^(class Model\b|from [\w.]+ import Model\b)", s)), None)
        deploy = (folder / "deploy.yml").is_file()
        evidence["server"] = dict(model_line=model_line, deploy_yml=deploy)
        missing = sorted(d for d in nested.get(name, ()) if not (folder / d).is_dir())
        row.update(server=bool(model_line and deploy), notes=notes, evidence=evidence,
                   missing_source_dirs=missing,
                   can_pass_standard_args=standard,
                   alternate_train=[fn for fn in ALTERNATE.get(name, []) if fn in tracked.get(name, {})])
        row["eval_sh"] = xpl_compat.direct_eval(folder, tracked, bool(review))
        if not review or row["train"] == "unknown":
            training = "unknown"
        elif row["train"] == "missing":
            training = "native" if row["alternate_train"] else "eval_only"
        elif row["train"] == "stub":
            training = "stub"
        else:
            training = "positional" if standard["train"] else "custom"
        row["training_entry"] = training
        policies[name] = row
    counts = dict(total=len(policies), server=sum(p["server"] for p in policies.values()))
    counts["missing_source_dirs"] = sum(bool(p["missing_source_dirs"]) for p in policies.values())
    counts["can_pass_standard_args"] = {}
    for stage in ("process_data", "train"):
        counts["can_pass_standard_args"][stage] = sum(p["can_pass_standard_args"][stage] for p in policies.values())
        counts[stage] = dict(Counter(p[stage] for p in policies.values()))
    counts["compatibility"] = xpl_compat.summarize(policies)
    return dict(revision=revision, counts=counts, policies=policies)


def markdown(report):
    counts = report["counts"]
    rows = [
        "# XPolicyLab 策略入口与 MILLI 适配条件",
        "",
        f"本地版本 `{report['revision']}`。共 {counts['total']} 个目录，含示例。"
        f"{counts['server']} 个目录包含 `model.py` 的 Model 定义或导入和 `deploy.yml`。",
        "",
        f"本次扫描发现 {counts['missing_source_dirs']} 个目录缺少 Git 树记录的一级子目录。"
        "下表列出缺少的目录，其中可能包含训练实现、配置或文档。齐全与否不代表依赖环境和权重已就绪。",
        "",
        "本表按源代码审阅结果分类。服务列只检查入口，未加载权重或执行策略。"
        "数据和训练两列的链接指向相应脚本的依据行，JSON 另含脚本 SHA-256。",
        "",
        "- standard 可以按上游约定传参。数据转换依次传入 bench_name、ckpt_name、env_cfg_type、action_type，训练再传入 seed 和 gpu_id。",
        "- custom 有实际逻辑，但需专用参数、环境配置或特定输入。stub 为占位或明确拒绝执行。missing 表示没有对应脚本。unknown 需重新核查。",
        "- ✓ 表示可传 MILLI 的标准位置参数，仍可能依赖专用环境变量、权重或数据。参数冲突、限定其他基准、自动下载或回退到其他数据集的入口不打勾。",
        "- 通用参数可解析并不保证 MILLI 可用。请分别核对 10 Hz、14 维双臂关节与夹爪间距、三路 RGB、任务语言、归一化和检查点。"
        "LeRobot、潜变量及其他专用格式需单独生成。请按各自 README 配置环境与权重。",
        "",
        "| 入口 | standard | custom | stub | missing | unknown |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for stage in ("process_data", "train"):
        rows.append(f"| {stage}.sh | " + " | ".join(str(counts[stage].get(k, 0))
                    for k in ("standard", "custom", "stub", "missing", "unknown")) + " |")
    rows += ["", "| 策略与文档 | 数据转换 | 训练 | 服务入口 | 未检出子目录 | 适配条件与风险 |", "|---|---|---|---|---|---|"]
    for name, p in report["policies"].items():
        base = f"https://github.com/XPolicyLab/XPolicyLab/blob/{report['revision']}/policy/{name}"
        cells = [f"[{name}]({base}/README.md)"]
        for stage in ("process_data", "train"):
            line = p["evidence"][stage].get("line")
            mark = " ✓" if p["can_pass_standard_args"][stage] else ""
            cells.append(f"[{p[stage]}{mark}]({base}/{stage}.sh#L{line})" if line else p[stage])
        server = p["evidence"]["server"]
        cells.append(f"[有]({base}/model.py#L{server['model_line']})" if p["server"] else "待确认")
        cells.append("、".join(f"`{name}`" for name in p["missing_source_dirs"]) or "—")
        extra = " ".join(f"[{Path(fn).name}]({base}/{fn})" for fn in p["alternate_train"])
        cells.append((p["notes"].replace("|", r"\|") + " " + extra).strip())
        rows.append("| " + " | ".join(cells) + " |")
    return "\n".join(rows) + "\n\n" + xpl_compat.table(report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xpl", type=Path, default=DEFAULT_XPL)
    parser.add_argument("--compatibility", action="store_true", help="Print the direct eval.sh audit as Markdown")
    parser.add_argument("--write-dir", type=Path, help="Also save policy_catalog.json and policy_catalog.md")
    args = parser.parse_args()
    report = catalog(args.xpl)
    text = json.dumps(report, indent=2, ensure_ascii=False)
    if args.write_dir:
        args.write_dir.mkdir(parents=True, exist_ok=True)
        (args.write_dir / "policy_catalog.json").write_text(text + "\n", encoding="utf-8")
        (args.write_dir / "policy_catalog.md").write_text(markdown(report), encoding="utf-8")
    print(xpl_compat.table(report) if args.compatibility else text)


if __name__ == "__main__":
    main()
