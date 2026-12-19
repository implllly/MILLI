# 生活精细操作扩展场景

[English](everyday-extension.md) · [原版六项任务](everyday.zh-CN.md)

`life expansion` 列出 24 项可选任务。`life list` 保留原版 6 项。两组都支持 `ac`、`dual_piper`、`tianji`、`piper`、`l5` 和 `panda`。两组均纳入[统一五维评测](evaluation.zh-CN.md#63-项任务的统一五维评测)。运行时给任务名加上 `life/` 前缀。命令行可以省略前缀。

在仓库根目录运行以下命令可检查相机和接口。Windows 使用 `.\milli.cmd` 替换 `bash milli`。请使用新的输出目录。`hold` 仅保持初始姿态，用于检查环境，正常结果为任务未完成。

```sh
bash milli life expansion
bash milli life views yellow-leaf runs/plant --arm ac --seed 4
bash milli life test mac-usb runs/usb --arm piper --seed 17 --hz 50 --observation proprio --agent hold --frames 2 --raw-only
bash milli life audit runs/usb
bash milli python tools/check_life.py --include-expansion --arm piper --seed 0
```

评测自己的策略时，使用[标准接口](everyday.zh-CN.md)和实际策略入口，移除两帧限制。原有 6 项和 [13 个家庭场景](everyday-expansion.zh-CN.md)可运行 `life demo`，工程示例使用已知位姿，不计入策略成绩。用 `life models` 查看独立产品模型，或直接加载[十套 MJCF](../examples/everyday-mjcf/README.md)。`life views` 和 RGB 观测需要安装渲染环境。附带产品场景的接触几何和外观网格分别定义。使用 `--video-renderer cycles` 可在评测后按外观网格渲染。

## 任务范围

- `mac-usb`、`mac-mag`、`p52`、`x230` 分别考查四种接头。完成要求包括夹持抬起、深度与轴线误差达到阈值、松手后持续就位 0.24 秒。`mac-mag` 对插头和机身施加双向磁力与力矩，松手后仍须通过相同的位置、角度和保持检查。
- `jotter` 从空笔杆开始。`jotter-change` 额外要求夹持并抽出旧芯，移开和释放后再使新芯就位。这两项都从已旋开的笔杆开始。
- `cabinet`、`chest` 要求拿起钥匙、插入、将锁芯旋转至少 80°，然后开门或掀盖到至少 40° 并连续保持 0.30 秒。允许扶住或抽出钥匙。`cabinet-stocked`、`chest-stocked` 还要求每件物品全程至少部分留在内腔且不碰桌面。
- `pods` 要求耳套就位、卡齿回弹，用双指夹住耳机，使耳套提高超过 6 毫米，保持连接且不接触耳机以外的物体，连续满 0.24 秒。

下表为其余 13 项。链接记录了几何、尺寸来源和仿真假设。两种笔杆、两类耳套和各款锁具的装配结构不同。

| 任务 | 图纸与操作 |
| --- | --- |
| --- | --- |
| [绿萝摘黄叶](../engine/milli_living/leaf_assets/SOURCE.md) · `yellow-leaf` | [Chen 的 Golden Pothos 对照数据](https://journals.ashs.org/downloadpdf/view/journals/hortsci/59/12/article-p1736.pdf#page=4)和[参数化花盆](../engine/milli_living/leaf_assets/POT.md)。夹住被遮挡的黄叶、带离节点，检查未摘掉健康叶。 |
| [笔记本 USB-C](../engine/milli_living/power_assets/SOURCE.md) · `laptop-usbc` | MNT Reform 3.0 的 J12 接口和 Adafruit 5978 插头。检查两侧触点压缩、插入深度及松手留置。 |
| [笔记本圆头](../engine/milli_living/power_assets/SOURCE.md) · `laptop-power` | MNT Reform R2 的 J1 接口与 5.5 × 2.1 毫米圆头。对准中针，压到弹片。 |
| [安装键帽](../engine/milli_living/keycap_assets/sources.md) · `keycap` | MIMKB-83、KeyV2 DSA 和 MX 开关。检查键帽定向、压入和回弹，记录夹指是否碰到邻键。 |
| [遥控器装 AA 电池](../engine/milli_living/remote_assets/SOURCE.md) · `remote` | [Innerscene 手柄](https://www.innerscene.com/tools/library/3d-parts/tv-remote-control-generic-rubber-key-pad-300c0333)、KiCad Keystone 双槽、FreeCAD 电池。两节电池极性相反，分别压缩弹簧。 |
| [完整换芯](../engine/milli_living/refill_assets/SOURCE.md) · `change-refill` | Cameron187 参数化笔杆与直插式笔芯。顶出旧芯、换抓抽出、放在一旁，再送入满墨新芯。 |
| [单独装芯](../engine/milli_living/refill_assets/SOURCE.md) · `refill` | 同一设计的装芯子任务。初态为一支空笔杆和一根新笔芯。 |
| [钥匙开双栓柜门](../engine/milli_living/cabinet_assets/SOURCE.md) · `door-key` | Foster 家具图与 Bachmann 历史双栓机构，重建为落地小柜。双手交接钥匙，插入、转动、收回双栓后拉门。 |
| [带锁收纳箱](../engine/milli_living/lock_assets/SOURCE.md) · `lockbox` | DrLex 模型配套的钥匙、弹性锁扣和箱盖。保持解锁并用另一只手掀盖。 |
| [扣衬衫纽扣](../engine/milli_living/shirt_assets/SOURCE.md) · `shirt-button` | FreeSewing Simon 纸样和四孔纽扣参数图。撑开扣眼，检查整颗通过、缝线和回弹保持。 |
| [压合自封袋](../engine/milli_living/zip_assets/SOURCE.md) · `zip-bag` | US4795269A 已公开的食品袋扣条剖面。17 段双钩逐段检查，允许任意压合顺序。 |
| [套耳机耳套](../engine/milli_living/ear_assets/SOURCE.md) · `ear-tip` | OpenEarable 2.0.1 机壳、椭圆出音嘴和论文图 5。检查两侧是否越过凸缘并回扣。 |

## 物体与布局

每个可操作总成都有自由根节点。花盆放在阳台地砖上，`door-key` 的柜体落在玄关地面上。其余场景使用桌面或操作台。插头与电线自然落下。铰链、锁舌、弹簧、杆件和叶柄连接均为物体内部结构。背景家具不参与接触。高柜抽样时会排除进入六种机械臂共同待机空间的位置。

同一版本、物理引擎、平台和种子可用于复查摆放。动力学步长为 0.5 毫秒。接头、笔芯在每次控制结束后检查。钥匙和耳套项目在 2 毫秒执行器步和控制周期末测量，首个合格点计为零，每个物理步检查中断，控制周期末判断是否结束。接触、材料和摩擦参数包含估算，结果不能替代实物验证。

## 产品尺寸与建模边界

本版以原厂公开图、产品说明、标准尺寸和可访问的零件 CAD 为依据，用程序生成几何。品牌公开文档、标准摘录、零件库和开放硬件的授权范围不同。本版缺少整机、整笔、钥匙和耳机的完整开源原厂 CAD，不应将整套模型标成厂商开源硬件或已通过实物复测。外壳和内部件分开记录。所有尺寸均以毫米为单位。

| 模型 | 可核对的尺寸与资料 | 重建与假设 |
| --- | --- | --- |
| `mac-mag` | [Apple · 14 英寸机身图](https://developer.apple.com/download/files/accessories/dimensional-drawings/macbook-pro-14-inch.pdf#page=4)与[Apple · 接口说明](https://support.apple.com/en-us/108928)给出 14 英寸 MacBook Pro 的外形和接口位置。机身 310.84 × 216.30，左侧 MagSafe 3 中心距机身中线 81.23。 | 按机身图的标注比例估读入口。五触点间距约 1.90，唇口约 16.54 × 3.31。握持包胶和 1.22 插入量为假设。运行时使用[磁吸等效模型](magsafe.md)，未模拟通电。 |
| `mac-usb` | 同一机身两个 USB-C 中心距中线 62.73 和 47.86，使用前者。[Adafruit 5978 · STEP](https://github.com/adafruit/Adafruit_CAD_Parts/blob/0be074c1c4855bdb660f1d18809d5897756d6f3c/5978%20USB-C%20Plug%20Breakout/5978%20USB-C%20Plug%20Breakout.step) 的鼻端约 8.25 × 2.40。[MNT Reform · J12](https://source.mnt.re/reform/reform/-/blob/73c561875a542665881ee8266c7242f327388084/reform2-motherboard30-pcb/reform2-motherboard30.kicad_pcb) 所引用母座约 8.34 × 2.56。[USB-IF 检验表](https://www.usb.org/sites/default/files/USB_Type-C_Compliance_Document_rev_1_2.pdf#page=48)用于比对公头。 | 跨厂商公开零件用于确定兼容接口，未取得 Apple 母座原始 CAD。6.50 为检查深度。触片刚度、包胶过渡与接触电阻未校准。适用的 CAD 来源与开放许可见[接口来源记录](../engine/milli_living/power_assets/SOURCE.md)。 |
| `p52` | 按[联想 P52 规格](https://psref.lenovo.com/syspool/Sys/PDF/ThinkPad/ThinkPad_P52/ThinkPad_P52_Spec.PDF)的非触控 ThinkPad P52 外形 377.4 × 252.3 及[P52 后视图 · 24 页](https://download.lenovo.com/pccbbs/mobiles_pdf/p52_ug_20m9_20ma_ug_en.pdf#page=24)定位。[联想方口外形尺寸](https://www.delock.de/produkt/87970/pdf.html?sprache=it#page=1)约 11 × 4.5。 | 端口横向坐标来自后视图估读。[同型 Slim Tip 长度](https://www.sparepartworld.com/lenovo/notebook/thinkpad-serie/t/thinkpad-t440-20b7-20b6/adapter-8547235)给出另一款同型件 11.5 的伸出长度，未核实 170 W 原装线的内部尺寸。中心针、弹片和防折套独立补建。 |
| `x230` | [X230 规格 · 2 页](https://psref.lenovo.com/syspool/Sys/PDF/withdrawnbook/ThinkPad_X230.pdf#page=2)给出机身 305 × 206.5。[X230 后视图 · 24 页](https://download.lenovo.com/ibmdl/pub/pc/pccbbs/mobiles_pdf/x230_x230i_ug_en.pdf#page=24)用于定位，[联想圆头规格](https://www.sparepartworld.com/laptop-spare-parts/ac-adapters/adapter-adlx65nct2a-144664615)给出同型适配器外径 7.9、内径 5.5、伸出量 11。 | 圆筒、绝缘环、细针及针座分层。轴向检查长度 10.71。接触弹片及其刚度有待复测。 |
| `jotter` | 参照[Parker 标准款](https://www.parkerpen.com/writing-types/collections/jotter/jotter-ballpoint-pen/SAP_1953170.html)、[Parker 换芯图 · 第 10 页](https://assets.parkerpen.com/is/content/NewellRubbermaid/FWLA/Parker/Warranty/prk_wrrnt_lflt_ln-en.pdf#page=10)与[ISO 12757-1 · 图 4 与表 3](https://cdn.standards.iteh.ai/samples/73283/1b0bbd644c4d451d877b3aeca1354456/ISO-12757-1-2017.pdf#page=9)。按 G2 标称外形构造 98.1 长、配合段直径 2.54、颈部 2.40、管身 5.80、尾冠 6.00 的替芯。 | 2.76 导孔、0.85 螺距、簧座与按动机构为工程估算。换芯场景保留新旧两支芯。笔杆已经打开，弹簧固定在座上。只检查换芯，不检查后杆旋合、按压和预紧。 |
| `cabinet` | [2100 柜锁 · 625 页](https://www.sugatsune.com/content/page-files/product-literature/catalog-201c-611-640-locks.pdf#page=15)与[LAMP 2100 产品页](https://global.sugatsune.com/global/en/arch/products/20411_a)显示单边钥匙外廓 38 × 20，锁体 37 × 45 × 10，锁舌伸出 7，扣板 12 × 55 × 0.8，开口 5 × 25。 | 以 2100-24 为外形参照。单边齿列及两面不同的铣槽为合成配合，未编码真实锁。以 90° 对应 7 的线性传动代替未公开的内部凸轮曲线。 |
| `chest` | [TAKIGEN · C-334](https://th.c.misumi-ec.com/en/book/TAK1_THA_01/pdf/1249.pdf#page=1)下半页给出钥匙外廓 46.5 × 25 和转片 90°，宽 19、厚 2.3，轴向两端距轴心 34 和 8。 | 双边齿列及铣槽为合成配合。箱盖扣钩、转片安装方向、锁芯阻力和箱体尺寸为假设。 |
| `pods` | 对照[Apple · 耳机六视图](https://developer.apple.com/download/files/accessories/dimensional-drawings/airpods-pro-2nd-generation.pdf#page=2)和[AirPods Pro 2 规格](https://support.apple.com/en-us/111834)。安装后包络约 21.80 × 24.00 × 30.89。安装方向参考[耳套装配说明](https://support.apple.com/en-euro/guide/airpods/dev7ed6f2ebc/web)。 | 将相同轮廓在两个正投影中配对，按 30.9 高度定标。通过拟合平面和椭圆得到约 6.61 × 5.42 的出音口。[Apple 耳套专利图](https://patents.google.com/patent/US11523205B2/en)只作机构参考。两侧独立扣齿各按预定轨迹张开约 0.226，硅胶、大变形和扣合力待实测。 |

### 木盒与柜体

- [Edwin W. Foster 木作图 149](https://www.gutenberg.org/cache/epub/43574/pg43574-images.html#fig149) 展示斜接和嵌入合页的盒子。[图 194](https://www.gutenberg.org/cache/epub/43574/pg43574-images.html#fig194) 展示框板门和分层柜体。原图分别是手帕盒和壁柜。本设计借用了构造，改了尺寸、分格、用途与锁具。名义宽 × 深 × 高分别为 258 × 184 × 108 mm 和 310 × 303 × 288 mm，不含凸出的拉手、合页和顶板出沿。柜内孔距按 32 mm 建模。外观模型保留木料切面、斜接、企口、五节合页、螺钉开槽、孔底和可见托钉。柜内层板和饰件固定在柜体上，不模拟木料变形、螺纹拆装或层板调节。
- [LAMP 2100 产品目录](https://www.sugatsune.com/content/page-files/product-literature/catalog-201c-611-640-locks.pdf#page=15) 和 [TAKIGEN C-334 目录](https://th.c.misumi-ec.com/en/book/TAK1_THA_01/pdf/1249.pdf#page=1) 提供五金参考。钥匙齿位为合成数据。外部轮廓、内装、门框、玻璃釉面、质量、接触柔度和阻力含估算值。内容物按常见尺寸参数化，仅作为可移动载荷。没有厂商完整开源 CAD，也没有实物校准或厂商认证。
- 木纹来自 Jenelle van Heerden 在 Poly Haven 发布的 [American Walnut Veneer](https://polyhaven.com/a/american_walnut_veneer) 和 [Oak Veneer 05](https://polyhaven.com/a/oak_veneer_05)，[CC0](https://polyhaven.com/license)。每套扫描的物理范围是 1000 × 1000 mm。[文件来源和哈希](../engine/milli_living/furniture_assets/sources.json) 可离线核验。盒身与盒盖共用展开坐标。柜门横档与立挺分别取向。Cycles 使用 4K 漫反射、2K 法线和粗糙度。
