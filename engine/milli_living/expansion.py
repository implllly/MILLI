"""Development catalog for opt-in household scenes. No published case IDs here."""

from milli_layouts.sampling import check_seed

from .domestic import SCENES, resolve
from .product_index import REVIEW_REPLACEMENTS, models

# Values describe the scorer's current scope, not a certification of hardware
# accuracy or policy performance. Source paths are relative to milli_living.
_PROTOTYPES = {
    "life/laptop-usbc": (
        "连接笔记本 USB-C 电源",
        "从桌面夹起电源线，对准侧面 USB-C 口插入。两面均可，检查双侧触点与松手留置。",
        "MNT Reform 3.0 主板版本，触点压力和摩擦为估算值。仅检查机械装配，不检测电流或协议。",
        "power_assets/SOURCE.md",
    ),
    "life/door-key": (
        "用钥匙打开家用双栓小柜",
        "拾起平钥匙，插到位并转动，收回两根锁舌，拉开柜门。",
        "按历史公开图重建，原双栓机构横装到下门框。未标定实物公差和操作力，未模拟住宅入户门。",
        "cabinet_assets/SOURCE.md",
    ),
    "life/ear-tip": (
        "给入耳式耳机装硅胶耳套",
        "拾起耳套，对正椭圆出音嘴，两侧越过凸缘并回扣，撤手后留置。",
        "耳套按公开装配图和机壳截面重建。内唇、刚度和摩擦为估算值，未标定拔脱力。",
        "ear_assets/SOURCE.md",
    ),
    "life/zip-bag": (
        "连续压合食品自封袋",
        "沿双钩扣条压合 17 段，检查两侧张开、回弹、漏封和松手保持。",
        "空袋平放。使用历史公开图纸的参数化复原。袋身为可移动薄片，未验证气密性。",
        "zip_assets/SOURCE.md",
    ),
    "life/lockbox": (
        "用匹配的钥匙打开带锁收纳箱",
        "拾起原配钥匙，插入、旋转并顶开弹性锁扣，在解锁时掀盖。",
        "家用小箱的弹性锁扣，区别于门锁。弹性与摩擦未标定，双手操作更合适。",
        "lock_assets/SOURCE.md",
    ),
    "life/laptop-power": (
        "给笔记本接圆头电源",
        "从桌面拿起带软线的插头，对正中针，插入并压到弹片，松手后检查留置。",
        "MNT Reform R2 圆口。未模拟通电。软线截取自由段，弹片刚度与摩擦尚未标定。",
        "power_assets/SOURCE.md",
    ),
    "life/remote": (
        "遥控器电池仓装入两节 AA 电池",
        "逐节拿起，按极性压入两槽，检查弹簧行程、两端触点及撤手后的稳定性。",
        "整机背面向上，仓盖已取下。未模拟拆盖、旧电池拆卸与通电。",
        "remote_assets/SOURCE.md",
    ),
    "life/keycap": (
        "安装单个键帽",
        "将散放的 1U 键帽压到十字轴，检查接触、压下行程、松手回弹与留置。",
        "只驱动目标轴。会记录夹指是否碰到邻键，长键稳定机构和实测拔脱力尚未覆盖。",
        "keycap_assets/sources.md",
    ),
    "life/change-refill": (
        "给圆珠笔换芯",
        "从自由笔杆取出旧芯，放在桌面一旁。将满墨新芯从锥口送入、推到位并松手。",
        "两支同规格直插式笔芯，使用可见的墨量区别。未模拟按动机构、墨水流动与试写。",
        "refill_assets/SOURCE.md",
    ),
    "life/refill": (
        "圆珠笔装新笔芯",
        "从笔杆锥口送入细管，检查中段进给、粗端入座与松手后的稳定性。",
        "已取出旧芯的单步子任务。完整换芯见 change-refill。",
        "refill_assets/SOURCE.md",
    ),
    "life/yellow-leaf": (
        "从阳台落地绿萝中摘除被遮挡的黄叶",
        "夹取目标叶并使其脱离，检查移离距离、健康叶完整性和植株姿态。",
        "植株几何参考实测资料。黄化、组织力学与脱落阈值仍属仿真假设。",
        "leaf_assets/SOURCE.md",
    ),
    "life/bottle": (
        "旋紧饮料瓶盖",
        "给空的 500 毫升 PET 整瓶旋盖，检查螺纹接触、螺旋进给和松手留置。",
        "瓶身直接采用 CC0 网格，瓶口和盖按 BOSL2 设计重建。未模拟液体、密封与防拆环，扭矩未经实物标定。",
        "bottle_assets/README.md",
    ),
    "life/shirt-button": (
        "扣衬衫纽扣",
        "将纽扣穿过另一侧门襟的扣眼，检查穿过顺序、形变与松手保持。",
        "衣身可动，有敞开及搭襟两类初态。只计靠领口的一颗。用被动折叠和横向收拢近似布料，示例从搭襟开始。",
        "shirt_assets/SOURCE.md",
    ),
}


def catalog(seed=None):
    """Preview the same placement proposals used by Everyday.prepare()."""
    if SCENES.keys() != _PROTOTYPES.keys():
        raise RuntimeError("household catalog and scene registry disagree")
    if seed is not None:
        seed = check_seed(seed)
        from engine.milli_robots.signals import plain

    from .domestic_reference import EXAMPLE_SEEDS, FAULTS, PLANS

    tasks = {}
    for key in SCENES:
        title, scope, limits, source = _PROTOTYPES[key]
        row = dict(
            status="prototype",
            runnable=True,
            zh=title,
            scope=scope,
            example_arms=[arm for k, arm in PLANS if key == k],
            example_seed=EXAMPLE_SEEDS[key],
            faults=FAULTS[key],
            limits=limits,
            source="engine/milli_living/" + source,
        )
        if key in REVIEW_REPLACEMENTS:
            row["geometry_revision"]="legacy-demo"
            row["model_review"]=list(REVIEW_REPLACEMENTS[key])
        if seed is not None:
            row["layout"] = plain(resolve(key)(seed).layout)
        tasks[key] = row
    return dict(
        version="everyday-expansion-preview",
        seed=seed,
        prototypes=len(SCENES),
        blocked=0,
        product_review=models(),
        tasks=tasks,
    )
