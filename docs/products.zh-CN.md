# MILLI 生活精细操作模型评审

[可直接加载的 10 套 MJCF](../examples/everyday-mjcf/README.md) · [木盒与柜子的构造、材质、带物品布局与复现步骤](furniture.zh-CN.md)

这一版重新构造了四个充电接口、Parker 换芯、两把柜箱钥匙和 AirPods 耳套。可用 `milli life models` 浏览八套模型，用 `milli life models cabinet runs/inspection/cabinet --seed 17` 生成不依赖机械臂的 MuJoCo 场景。单独的产品评审不改变原有机器人基线、分数或训练数据格式。旧示例的七个相关任务在 `life prototypes` 里有 `geometry_revision=legacy-demo` 和新版模型入口。

## 图纸与建模边界

本版以原厂公开图、产品说明、标准尺寸和可访问的零件 CAD 为依据，用程序生成几何。品牌公开文档、标准摘录、零件库和开放硬件的授权范围不同。本版缺少整机、整笔、钥匙和耳机的完整开源原厂 CAD，不应将整套模型标成厂商开源硬件或已通过实物复测。外壳和内部件分开记录。所有尺寸均以毫米为单位。

| 模型 | 可核对的尺寸与资料 | 重建与假设 |
| --- | --- | --- |
| `mac-mag` | [Apple · 14 英寸机身图](https://developer.apple.com/download/files/accessories/dimensional-drawings/macbook-pro-14-inch.pdf#page=4)与[Apple · 接口说明](https://support.apple.com/en-us/108928)给出 14 英寸 MacBook Pro 的外形和接口位置。机身 310.84 × 216.30，左侧 MagSafe 3 中心距机身中线 81.23。 | 按机身图的标注比例估读入口。五触点间距约 1.90，唇口约 16.54 × 3.31。握持包胶和 1.22 插入量为假设。运行时使用[磁吸等效模型](magsafe.md)，未模拟通电。 |
| `mac-usb` | 同一机身两个 USB-C 中心距中线 62.73 和 47.86，使用前者。[Adafruit 5978 · STEP](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/5978%20USB-C%20Plug%20Breakout/5978%20USB-C%20Plug%20Breakout.step) 的鼻端约 8.25 × 2.40。[MNT Reform · J12](https://source.mnt.re/reform/reform/-/blob/73c561875a542665881ee8266c7242f327388084/reform2-motherboard30-pcb/reform2-motherboard30.kicad_pcb) 所引用母座约 8.34 × 2.56。[USB-IF 检验表](https://www.usb.org/sites/default/files/USB_Type-C_Compliance_Document_rev_1_2.pdf#page=48)用于比对公头。 | 跨厂商公开零件用于确定兼容接口，未取得 Apple 母座原始 CAD。6.50 为检查深度。触片刚度、包胶过渡与接触电阻未校准。适用的 CAD 来源与开放许可见[接口来源记录](../engine/milli_living/power_assets/SOURCE.md)。 |
| `p52` | 按[联想 P52 规格](https://psref.lenovo.com/syspool/Sys/PDF/ThinkPad/ThinkPad_P52/ThinkPad_P52_Spec.PDF)的非触控 ThinkPad P52 外形 377.4 × 252.3 及[P52 后视图 · 24 页](https://download.lenovo.com/pccbbs/mobiles_pdf/p52_ug_20m9_20ma_ug_en.pdf#page=24)定位。[联想方口外形尺寸](https://www.delock.de/produkt/87970/pdf.html?sprache=it#page=1)约 11 × 4.5。 | 端口横向坐标来自后视图估读。[同型 Slim Tip 长度](https://www.sparepartworld.com/lenovo/notebook/thinkpad-serie/t/thinkpad-t440-20b7-20b6/adapter-8547235)给出另一款同型件 11.5 的伸出长度，未核实 170 W 原装线的内部尺寸。中心针、弹片和防折套独立补建。 |
| `x230` | [X230 规格 · 2 页](https://psref.lenovo.com/syspool/Sys/PDF/withdrawnbook/ThinkPad_X230.pdf#page=2)给出机身 305 × 206.5。[X230 后视图 · 24 页](https://download.lenovo.com/ibmdl/pub/pc/pccbbs/mobiles_pdf/x230_x230i_ug_en.pdf#page=24)用于定位，[联想圆头规格](https://www.sparepartworld.com/laptop-spare-parts/ac-adapters/adapter-adlx65nct2a-144664615)给出同型适配器外径 7.9、内径 5.5、伸出量 11。 | 圆筒、绝缘环、细针及针座分层。轴向检查长度 10.71。接触弹片及其刚度有待复测。 |
| `jotter` | 参照[Parker 标准款](https://www.parkerpen.com/writing-types/collections/jotter/jotter-ballpoint-pen/SAP_1953170.html)、[Parker 换芯图 · 第 10 页](https://assets.parkerpen.com/is/content/NewellRubbermaid/FWLA/Parker/Warranty/prk_wrrnt_lflt_ln-en.pdf#page=10)与[ISO 12757-1 · 图 4 与表 3](https://cdn.standards.iteh.ai/samples/73283/1b0bbd644c4d451d877b3aeca1354456/ISO-12757-1-2017.pdf#page=9)。按 G2 标称外形构造 98.1 长、配合段直径 2.54、颈部 2.40、管身 5.80、尾冠 6.00 的替芯。 | 2.76 导孔、0.85 螺距、簧座与按动机构为工程估算。场景保留新旧两支芯。配合检查覆盖新芯送入和后杆旋合，弹簧在座上固定，未测按压和预紧。 |
| `cabinet` | [2100 柜锁 · 625 页](https://www.sugatsune.com/content/page-files/product-literature/catalog-201c-611-640-locks.pdf#page=15)与[LAMP 2100 产品页](https://global.sugatsune.com/global/en/arch/products/20411_a)显示单边钥匙外廓 38 × 20，锁体 37 × 45 × 10，锁舌伸出 7，扣板 12 × 55 × 0.8，开口 5 × 25。 | 以 2100-24 为外形参照。单边齿列及两面不同的铣槽为合成配合，未编码真实锁。以 90° 对应 7 的线性传动代替未公开的内部凸轮曲线。 |
| `chest` | [TAKIGEN · C-334](https://th.c.misumi-ec.com/en/book/TAK1_THA_01/pdf/1249.pdf#page=1)下半页给出钥匙外廓 46.5 × 25 和转片 90°，宽 19、厚 2.3，轴向两端距轴心 34 和 8。 | 双边齿列及铣槽为合成配合。箱盖扣钩、转片安装方向、锁芯阻力和箱体尺寸为假设。 |
| `pods` | 对照[Apple · 耳机六视图](https://developer.apple.com/download/files/accessories/dimensional-drawings/airpods-pro-2nd-generation.pdf#page=2)和[AirPods Pro 2 规格](https://support.apple.com/en-us/111834)。安装后包络约 21.80 × 24.00 × 30.89。安装方向参考[耳套装配说明](https://support.apple.com/en-euro/guide/airpods/dev7ed6f2ebc/web)。 | 将相同轮廓在两个正投影中配对，按 30.9 高度定标。通过拟合平面和椭圆得到约 6.61 × 5.42 的出音口。[Apple 耳套专利图](https://patents.google.com/patent/US11523205B2/en)只作机构参考。两侧独立扣齿各按预定轨迹张开约 0.226，硅胶、大变形和扣合力待实测。 |

### 换芯选型

Parker Jotter 有常见的旋开、抽出和换入动作，标准 G2 替芯的外廓有可核对的尺寸。[三菱替芯规格表](https://www.mpuni.co.jp/customer/pdf/ans_09_01.pdf)和[三菱直径](https://onlineshops.mpuni.co.jp/shop/shopdetail.html?brandcode=000000000133&search=&sort=)列出三菱 SXR-600，98.2 长、约 5.9 粗，可作为相近尺寸的交叉验证候选。[百乐配芯表 · 第 7 页](https://www.pilot.co.jp/support/BP_kaeshin2023.pdf#page=7)中的 Pilot G-2 用 LG2RF，长 110.5，与 ISO G2 不同。没有把这两种笔芯当作已验证的通用替换件。

## 复现

在仓库根目录使用 MILLI 的 Python 环境和现有环境入口。下面是 Windows PowerShell 示例。Linux 可用 `bash milli` 和当前安装 MILLI 的 Python 执行。场景导出会创建新文件夹，目标已存在时会中止以防覆盖。模型编号独立于机械臂配置。

```powershell
$names = 'mac-mag','mac-usb','p52','x230','jotter','cabinet','chest','pods'
$env:PYTHONPATH = (Get-Location).Path + ';' + (Get-Location).Path + '\engine'
$python = '.\.venv\Scripts\python.exe'
$dest = 'runs/product-study'
.\milli.cmd life models
foreach ($name in $names) {
    .\milli.cmd life models $name "$dest/simulation/$name" --seed 17
}
& $python tools/product_package.py "$dest/models" @names
& $python tools/product_sections.py "$dest/models" @names
& $python tools/product_inspector.py "$dest/models" @names
& $python tools/check_product_models.py --report "$dest/release-checks.json" --seeds 0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 17 37 93
& $python tools/product_turn.py "$dest/simulation" cabinet chest
& $python tools/product_replay.py "$dest/simulation" "$dest/models"
```

`product_package` 依赖项目使用的 NumPy、SciPy、trimesh、OpenCV、Pillow、Shapely 和三角剖分后端。检查过的运行环境使用 MuJoCo 3.16.0。线框生成额外使用 Numba，独立求交额外使用 manifold3d。可安装至专用目录后加到 PYTHONPATH。不要把渲染用的 bpy 环境与仿真环境混装。

```powershell
& $python tools/product_wire.py "$dest/models" @names --size 1400 --ss 2
& $python tools/product_verify.py "$dest/simulation" @names
& $python tools/product_offsets.py --report "$dest/offsets.json"
& $python tools/product_layout.py "$dest/models" @names --seeds 17 37 93
```

`product_layout` 导出落放后的本地几何和关节姿态供材质渲染使用。`product_replay` 输出的是锁具测试轨迹。使用项目已经安装好 bpy、材质与 HDR 资源的 RGB Python 运行下列渲染工具。把 `$rgb` 设为该解释器的路径。有可用的 Cycles GPU 设备才加 `--gpu`。

```powershell
& $rgb tools/product_photo.py "$dest/models" @names --width 1520 --samples 24
& $rgb tools/product_release_photo.py "$dest/models" @names --width 1440 --samples 24 --seeds 17 93
& $rgb tools/product_motion.py "$dest/models" "$dest/frames" @names jotter-couple --frames 96 --width 1152 --samples 15
& $rgb tools/product_turn_photo.py "$dest/models" "$dest/load" cabinet chest --width 960 --samples 16
```

不同尺寸的静帧另有近摄版本。`product_motion` 输出 24 fps 的规定姿态检查序列，每镜头 96 帧。换芯另有旋合镜头 `jotter-couple`。锁具接触回放从 `turn.json` 读取 48 Hz 采样，以 24 fps 约半速观看。画幅、采样与显示设备可能影响外观。

## 怎样复核几何

- `models/<编号>/manifest.json` 中的 `parts` 对应两个 NPZ 文件。第 i 个零件的顶点在 `v{i}`，三角形索引在 `f{i}`，均从 0 开始。长度为毫米，Z 轴朝上。`poses` 是展示用变换，与装配和随机落放初态分开。两个 GLB 采用米和 Y 轴向上。
- `surface` 记录带材质的索引几何。`contact` 为独立凸体、盒和圆柱的预览。圆柱预览用 64 段，MuJoCo 仍使用解析圆柱。零件配合检查不使用可见表面贴图判定接触。
- `sections.json` 的 `views` 按所选完整零件统计面数和边长。三角边在单个零件内按索引去重。裁剪、遮挡不会减少统计的背面。P50 是中位数，P95 是第 95 百分位数。数值包含长直面。单看三角面数量无法说明几何公差或抓取难度。
- `profiles` 为局部坐标中的装配平面交线。弯曲表面使用原始三角面求交，未替换为光滑曲线。出音口含声网，扣环含滤网，另提供独立的 `flange`、`snap-ring` 和 `tooth` 视图供检查。
- `simulation/<编号>/table.xml` 是可迁移 MJCF，必须和同级 `shapes` 一起保留。桌面固定，主要物件有自由根关节。线缆有 19 个被动球关节。无抬高插头的小台、隐藏卡位或插入成功触发器。单独加载 XML 只包含机械结构。`mac-mag` 的磁力由 Python 运行时逐步计算。评审图中带纹理的 RGB 输出和 MuJoCo 默认查看器材质有差异。
- `review.json` 记录 3 秒落放的初态、末态和 9 条独立装配路径。正向检查要求碰撞穿入小于 0.005 mm，错位反例大于 0.015 mm。错位包含平移、过推或角度干涉，不能用来证明特定公差。装配路径为规定位置，没有外力积分。
- `surface-fit.json` 对上述 729 个姿态另算外观面之间的实体交集。只检查当前装配步骤的固定件与活动件，包围盒不相交的直接排除。每对零件的体积超过 0.0000001 mm³ 记一次干涉。该检查不覆盖采样之间、随机抓取或任意同组零件间的自交。
- `release-checks.json` 为八套模型在 19 个种子上的自由落放检查，合计 152 次。记录超过 0.03 mm 的初始穿入、非有限状态、仿真告警和末态速度，并核对相对位姿随种子变化。17 与 93 两组有材质图。随机范围为本次设定，不能视作全部生活布局分布。

## 比对装配到位后的横向间隙

`tools/product_offsets.py` 使用最终装配姿态。保持 X 和角度固定，将活动组分别沿局部 +Y、−Y、+Z 和 −Z 移动。耳套在终点的两个扣齿均已复位。每 0.025 mm 取样，首次出现干涉后，在相邻两点之间进行五次二分，输出一组宽度约为 0.000781 mm 的无干涉、干涉端点及对应零件。碰撞层以 MuJoCo 报告的最大穿入超过 0.0001 mm 为准，外观层以单对实体交集体积超过 0.0000001 mm³ 为准。该测试只比较最终姿态的两层几何。两种检测有各自的阈值，有限步长也可能漏掉更早出现的窄干涉区。

复核中，锁孔改为直接按法线偏移后的孔壁构造碰撞面。耳套将扣齿和两侧肩部分段，避免凸包填平倒扣，出音口增加轴向采样。X230 圆口的三片弹片加入接触。九个阶段、四个方向共 36 组检查中，两层模型首次命中位移的最大差值由 0.0742 降至约 0.0055 mm。参考结果包括首次命中的零件、区间和查询次数，不能作为厂商公差或制造精度。

## 两个独立的接触传力试验

从已对正、距孔口 7 mm 的位置开始。外部测试驱动器只对自由钥匙施加力和力矩，沿轴送入后绕轴转动。驱动器使用外壳坐标，锁芯没有跟随钥匙的焊接约束，锁芯角没有被写成指令。柜锁内部有传动关系，箱锁转片刚接在锁芯上。另按相同的铰链载荷施加开门或开盖力矩，反例不插钥匙。两组都从 0 开始逐步加载，0.1 秒达到相同的目标力矩。相同载荷指同一把锁的两次试验。

记录在对应 `turn.json` 中，外部载荷试验以 0.25 ms 积分，典型落放以 0.5 ms 积分。规定的 40° 为观测截止角。锁住时开启小于 0.8°、开锁后可达 40° 附近、实际测到相关接触、最大动态穿入小于 0.03 mm 且无警告才接受。金属止挡与扣板另设接触柔度。用途是检验模型内的接触与运动次序，未验证真实锁芯的齿码鉴别、材料刚度、摩擦、耐久或机器人自主拾取。
