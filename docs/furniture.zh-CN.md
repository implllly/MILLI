# 木盒与柜子

本轮调整 `milli life models chest` 和 `milli life models cabinet`。默认导出空置家具。增加 `--contents` 时，首饰盒里有手镯和指环，柜内有两个小罐和一本布面本。内容物均有自由关节。两种布局的钥匙、家具起始位姿使用同一随机数序列。箱体和钥匙均直接落在桌面上。室内照片的窗框、书本、花器和室外枝叶仅参与渲染，不在 MJCF 的接触空间内。

## 依据与改制

- [Edwin W. Foster 木作图 149](https://www.gutenberg.org/cache/epub/43574/pg43574-images.html#fig149) 展示斜接和嵌入合页的盒子。[图 194](https://www.gutenberg.org/cache/epub/43574/pg43574-images.html#fig194) 展示框板门和分层柜体。原图分别是手帕盒和壁柜。本设计借用了构造，改了尺寸、分格、用途与锁具。名义宽 × 深 × 高分别为 258 × 184 × 108 mm 和 310 × 303 × 288 mm，不含凸出的拉手、合页和顶板出沿。柜内孔距按 32 mm 建模。外观模型保留木料切面、斜接、企口、五节合页、螺钉开槽、孔底和可见托钉。柜内层板和饰件固定在柜体上，不模拟木料变形、螺纹拆装或层板调节。
- [LAMP 2100 产品目录](https://www.sugatsune.com/content/page-files/product-literature/catalog-201c-611-640-locks.pdf#page=15) 和 [TAKIGEN C-334 目录](https://th.c.misumi-ec.com/en/book/TAK1_THA_01/pdf/1249.pdf#page=1) 提供五金参考。钥匙齿位为合成数据。外部轮廓、内装、门框、玻璃釉面、质量、接触柔度和阻力含估算值。内容物按常见尺寸参数化，仅作为可移动载荷。没有厂商完整开源 CAD，也没有实物校准或厂商认证。
- 木纹来自 Jenelle van Heerden 在 Poly Haven 发布的 [American Walnut Veneer](https://polyhaven.com/a/american_walnut_veneer) 和 [Oak Veneer 05](https://polyhaven.com/a/oak_veneer_05)，[CC0](https://polyhaven.com/license)。每套扫描的物理范围是 1000 × 1000 mm。[文件来源和哈希](../engine/milli_living/furniture_assets/sources.json) 可离线核验。盒身与盒盖共用展开坐标。柜门横档与立挺分别取向。Cycles 使用 4K 漫反射、2K 法线和粗糙度，GLB 内嵌三张原图，MuJoCo 的 MSH 使用分缝 UV 与 2K 颜色贴图。查看器的反射、阴影和绒面会与离线图片有差异。

## 生成与检查

在基线项目安装好依赖后运行。下列命令使用独立的新输出目录。三角实体检查还需 `manifold3d==3.4.1`。

```sh
bash milli life models chest run/empty/simulation/chest --seed 17
bash milli life models cabinet run/empty/simulation/cabinet --seed 17
bash milli python tools/product_layout.py run/empty/models chest cabinet --seeds 17 37 93
bash milli python tools/product_turn.py run/empty/simulation chest cabinet
bash milli python tools/product_replay.py run/empty/simulation run/empty/models
bash milli python tools/product_furniture_glb.py run/empty/models run/empty/glb chest cabinet
bash milli python tools/check_furniture_swing.py run/empty/models run/empty/checks
bash milli life models chest run/stock/simulation/chest --seed 17 --contents
bash milli life models cabinet run/stock/simulation/cabinet --seed 17 --contents
bash milli python tools/product_layout.py run/stock/models chest cabinet --seeds 17 93 --contents
bash milli python tools/product_turn.py run/stock/simulation chest cabinet --target 75
bash milli python tools/product_replay.py run/stock/simulation run/stock/models
bash milli python tools/product_furniture_glb.py run/stock/models run/stock/glb chest cabinet
```

使用项目 RGB 环境生成材质图和影片帧。OptiX 可用时可以追加 `--gpu`。历史机位对比可加 `--reference` 指向旧版的 models 目录，该目录需包含先前的三角阵列和动作记录。机位对比只传递摄像机参数。

```sh
engine/optics/cpu/bin/python tools/product_furniture_photo.py run/empty/models run/empty/stills chest cabinet --width 2048 --samples 64 --fstop 17
engine/optics/cpu/bin/python tools/product_furniture_photo.py run/stock/models run/stock/stills chest cabinet --views hero study inside hinge latch finish --width 2048 --samples 62 --return-light --fstop 15
engine/optics/cpu/bin/python tools/product_furniture_photo.py run/stock/models run/stock/wire chest cabinet --views hinge latch finish hero lock --width 1920 --samples 96 --return-light --wire
bash milli python tools/product_turn_photo.py run/empty/models run/empty/frames chest cabinet --width 1440 --samples 26
```

## 试验边界

起始对正的钥匙由测试驱动器外力送入并转动。柜锁为锁芯联动直线锁舌，箱锁为锁芯带动转片。同力矩无钥匙对照用于验证锁止。试验达到指定角度时停止记录，不推断自保持、最大角度、真实开锁力矩或机器人成功率。GLB 静态姿态为随机落放，播放轨道从独立的已对正试验开始。空箱和收纳场景的角度阈值分别为 40° 与 75°。照片中的物品均来自对应轨迹或落放结果。

`check_furniture_swing.py` 对柜门和柜身、盒盖和盒身作离散实体交集检查，容积阈值为 0.00001 mm³。该检查不包含旋转锁芯、滑动锁舌、钥匙与自由放置的物品。活动锁具的接触另由 `product_turn.py` 运行。外观网格和接触几何独立。螺钉、饰线等微小细节不单设碰撞体。
