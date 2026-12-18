"""Public reference names for pre-policy model inspections.

The scored Everyday suite and the earlier example policies stay reproducible.
The named designs belong to an inspection pathway with no success score.
"""

NAMES_ZH = {
    "mac-mag": ("MacBook Pro 14 英寸 · MagSafe 3", "五点触头与沉孔"),
    "mac-usb": ("MacBook Pro 14 英寸 · USB-C", "双面触片、插头内衬与舌板"),
    "p52": ("ThinkPad P52 · Slim Tip", "后置方口、外套与中心针"),
    "x230": ("ThinkPad X230 · 圆口", "同心套筒与中心针"),
    "jotter": ("Parker Jotter · G2 笔芯", "新旧芯、笔尖导向与笔杆旋合"),
    "cabinet": ("LAMP 2100 型柜锁钥匙", "单边齿形、纵槽、直线锁舌和柜门"),
    "chest": ("TAKIGEN C-334 型箱锁钥匙", "双边齿形、转片、扣钩和箱盖"),
    "pods": ("AirPods Pro 2 · 耳套", "椭圆出音口与双侧扣舌"),
}

REVIEW_REPLACEMENTS = {
    "life/door-key": ("cabinet",),
    "life/lockbox": ("chest",),
    "life/ear-tip": ("pods",),
    "life/refill": ("jotter",),
    "life/change-refill": ("jotter",),
    "life/laptop-power": ("mac-mag", "p52", "x230"),
    "life/laptop-usbc": ("mac-usb",),
}


def models():
    return dict(
        version="product-study-1",
        status="model-review",
        robot_policy=False,
        ledger="docs/products.zh-CN.md",
        units="mm",
        designs={
            name: dict(
                product=label,
                region=scope,
                export=f"milli life models {name} runs/{name} --seed 17",
            )
            for name, (label, scope) in NAMES_ZH.items()
        },
    )
