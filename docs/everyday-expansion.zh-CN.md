# Everyday 家庭场景的工程示例

[24 项扩展任务](everyday-extension.zh-CN.md)中有 13 项提供已知初始位姿的工程示例，用来核对摆放、接触和判分。运行 `life prototypes` 可查看示例、反例参数和默认种子。[原有六项任务](everyday.zh-CN.md)仍由 `life list` 单独列出。所有工程示例均标记为 privileged，不能作为策略得分。

## 品牌模型评审

[产品模型与资料](products.zh-CN.md)介绍了四种电脑电源接头、换芯、柜锁、箱锁和耳套。可用 `life models` 单独检查产品几何。下表中的通用机型和部件采用不同图纸，任务编号各自独立。

## 先试一个场景

在已安装依赖的仓库根目录运行。下列命令使用 Windows PowerShell。Linux 将 `.\milli.cmd` 换成 `bash milli`。生成任务录像、静态画面和 RGB 观测需要安装渲染组件。每次生成请指定新输出路径。

```powershell
.\milli.cmd life prototypes
.\milli.cmd life prototypes --seed 4
.\milli.cmd life demo yellow-leaf runs/leaf
.\milli.cmd life audit runs/leaf
.\milli.cmd life replay runs/leaf runs/leaf.mp4 --width 960 --fps 20 --samples 16
.\milli.cmd life views yellow-leaf runs/leaf-views --arm ac --seed 4
.\milli.cmd python tools/review_domestic.py runs/leaf-review --tasks yellow-leaf=4
```

`demo` 默认选择下表中已核验的机械臂与布局。控制脚本知道初始几何，求解逆运动学后只发送 50 Hz 关节与夹爪指令。示例不替代闭环策略。显式指定其他手臂或种子可能无法规划，或在真实接触后失败。任务不会为了示例改变布局。`test` 和 `views` 省略种子会重新抽样。离线特写和判分数据只用于评审。

## 场景、图纸与核对重点

编号与评审页和图册一致。每个任务名链接到本地来源记录。原图、许可、尺寸提取、与原设计的差异和仿真假设列在其中。

| 编号 | 任务 | 示例手臂 · 种子 | 图纸和观察重点 | 反例参数 |
| --- | --- | --- | --- | --- |
| 01 | [绿萝摘黄叶](../engine/milli_living/leaf_assets/SOURCE.md) · `yellow-leaf` | Piper · 4 | [Chen 的 Golden Pothos 对照数据](https://journals.ashs.org/downloadpdf/view/journals/hortsci/59/12/article-p1736.pdf#page=4)和[参数化花盆](../engine/milli_living/leaf_assets/POT.md)。夹住被遮挡的黄叶、带离节点，检查未摘掉健康叶。 | `open` |
| 02 | [笔记本 USB-C](../engine/milli_living/power_assets/SOURCE.md) · `laptop-usbc` | Piper · 5 | MNT Reform 3.0 的 J12 接口和 Adafruit 5978 插头。检查两侧触点压缩、插入深度及松手留置。 | `shallow` |
| 03 | [笔记本圆头](../engine/milli_living/power_assets/SOURCE.md) · `laptop-power` | Piper · 5 | MNT Reform R2 的 J1 接口与 5.5 × 2.1 毫米圆头。对准中针，压到弹片。 | `shallow` |
| 04 | [安装键帽](../engine/milli_living/keycap_assets/sources.md) · `keycap` | AC-One · 1 | MIMKB-83、KeyV2 DSA 和 MX 开关。检查键帽定向、压入和回弹，记录夹指是否碰到邻键。 | `offset` |
| 05 | [遥控器装 AA 电池](../engine/milli_living/remote_assets/SOURCE.md) · `remote` | Piper · 80 | [Innerscene 手柄](https://www.innerscene.com/tools/library/3d-parts/tv-remote-control-generic-rubber-key-pad-300c0333)、KiCad Keystone 双槽、FreeCAD 电池。两节电池极性相反，分别压缩弹簧。 | `one` |
| 06 | [完整换芯](../engine/milli_living/refill_assets/SOURCE.md) · `change-refill` | Piper · 20 | Cameron187 参数化笔杆与直插式笔芯。顶出旧芯、换抓抽出、放在一旁，再送入满墨新芯。 | `reuse`、`empty` |
| 07 | [单独装芯](../engine/milli_living/refill_assets/SOURCE.md) · `refill` | Piper · 20 | 同一设计的装芯子任务。初态为一支空笔杆和一根新笔芯。 | `short` |
| 08 | [钥匙开双栓柜门](../engine/milli_living/cabinet_assets/SOURCE.md) · `door-key` | AC-One · 0 | Foster 家具图与 Bachmann 历史双栓机构，重建为落地小柜。双手交接钥匙，插入、转动、收回双栓后拉门。 | `insert`、`turn` |
| 09 | [带锁收纳箱](../engine/milli_living/lock_assets/SOURCE.md) · `lockbox` | AC-One · 3 | DrLex 模型配套的钥匙、弹性锁扣和箱盖。保持解锁并用另一只手掀盖。 | `insert`、`turn` |
| 10 | [扣衬衫纽扣](../engine/milli_living/shirt_assets/SOURCE.md) · `shirt-button` | Piper · 41 | FreeSewing Simon 纸样和四孔纽扣参数图。撑开扣眼，检查整颗通过、缝线和回弹保持。 | `press` |
| 11 | [压合自封袋](../engine/milli_living/zip_assets/SOURCE.md) · `zip-bag` | Piper · 4 | US4795269A 已公开的食品袋扣条剖面。17 段双钩逐段检查，允许任意压合顺序。 | `skip` |
| 12 | [套耳机耳套](../engine/milli_living/ear_assets/SOURCE.md) · `ear-tip` | Piper · 16 | OpenEarable 2.0.1 机壳、椭圆出音嘴和论文图 5。检查两侧是否越过凸缘并回扣。 | `shallow`、`across` |
| 13 | [旋紧瓶盖](../engine/milli_living/bottle_assets/README.md) · `bottle` | Panda · 2 | [Innerscene 瓶身](https://www.innerscene.com/tools/library/3d-parts/pet-beverage-bottle-500-ml-with-screw-cap-bc40e476)与 BOSL2 的 PCO 1881 瓶口和瓶盖。检查斜螺纹的接触、轴向进给、换抓和释放。 | `press`、`partial` |

## 支撑、摆放和材质

- 花盆直接落在阳台地砖上，柜子直接落在玄关地面。其余模型使用书桌、茶几、叠衣桌或厨房操作台。物理支撑面高度为 0。场景不含抬高插头的垫台、世界固定夹具或对位吸附。弹簧、铰链、连杆和叶柄连接属于物体自身结构。背景家具、墙面器具不参与接触。
- 每个可操作总成保留自由根节点。笔记本依靠机身脚垫直接接触桌面，接电线在重力下垂落到桌边。不同机械臂使用相同的摆放分布，排除初始干涉和明显出画的位置。相同代码、任务和种子可复现初始提案。
- 绿萝有 14 条藤和 34 片叶。叶形、卷曲、斑锦和枯斑由程序生成。目标在四个叶节之间变化。健康叶脱落、盆体过度倾倒或未夹持就脱落都会失败。测得的叶长、叶宽、叶面积和节间长度与假定的断裂阈值分开记录。
- `life views` 提供策略能够使用的机载观测。`tools/review_domestic.py` 另给出离线全景和两个近景，输出目录内的 `capture.json` 标注机位与种子。收纳箱参考回放可从两侧固定机位切换，避免腕部遮挡开锁与掀盖两个过程。

## 复现与边界

```powershell
.\milli.cmd life demo zip-bag runs/bag-failed --fault skip
.\milli.cmd life audit runs/bag-failed
.\milli.cmd life test remote runs/remote-hold --arm piper --seed 80 --agent hold --frames 15 --observation proprio
.\milli.cmd python tools/check_domestic_actions.py runs/examples
.\milli.cmd python tools/check_domestic_actions.py runs/examples --audit-only
.\milli.cmd python tools/check_domestic.py --seeds 16 --arms ac piper dual_piper l5 panda tianji --include-leaf
.\milli.cmd python tools/check_power_layouts.py --seeds 4096
.\milli.cmd python tools/check_yellow_leaf.py --seeds 120
.\milli.cmd python tools/review_domestic.py runs/box.mp4 --lockbox-trace runs/examples/lockbox/success/trace.npz
```

以下为早期开发版在 Windows、MuJoCo 3.16.0 上的历史检查记录。当前版本可用上面的命令重新检查。

| 检查 | 范围和结果 |
| --- | --- |
| 关节动作 | 13 条完整示例成功，18 条同布局反例失败。31 条均重新执行保存的动作，逐步核对关节状态、观测哈希和判决。 |
| 待机检查 | 13 个场景 × 16 个种子 × 6 个平台，共 1,248 组。复位和待机时未观察到机械臂与任务物件接触，静止误判为 0。头部相机中交互参考点到图像边缘最近约 15 像素，未计入遮挡。 |
| 短图像复验 | 16 组 3 步静止样本，宽度 160、每像素 1 个样本、观测步距 2，带图像重建一致。高质量离线渲染用来人工评审。 |
| 线缆与遮挡 | 每种接电方案检查 4,096 个布局，软线长度 504–936 毫米。120 次绿萝复位中，AC-One 头部机位抽样的绿叶遮挡比例约 19%–53%。 |

待机检查不验证全部平台可达，示例轨迹也不代表在随机布局上的成功率。衬衫参考动作仅覆盖门襟搭合的初态。软塑料、弹性件、织物、叶片的接触与刚度为降阶近似，未通过实物力学标定。接电和电池只判断机械接触，尚未检查充电、通电或电气协议。自封袋不检测气密性。

下表两项笔记本示例使用 MNT Reform，四种品牌接头另见产品模型文档。硅胶耳套的内部唇边、插头包胶、柜门公差等包含估算。历史公开图重建件、开放 CAD 和参数化开源设计的许可与几何精度各不相同。本轮尚未逐款验证商用品的应用规模和制造公差。
