# Task catalog · 任务清单

[63 项统一五维评测](evaluation.zh-CN.md#63-项任务的统一五维评测) · [Unified 63-task scorecard](evaluation.md#unified-five-capability-evaluation) · [MILLI Everyday](everyday.md) · [日常精细操作任务、相机与判决规则](everyday.zh-CN.md)

## Industrial registry · 工业任务

Each row links to the workcell and lists executable case counts for each robot. A dash means that robot has no registered case for the task. The columns sum to 934. Use `bash milli criteria N` for the per-task reference checks and `bash milli cases --number N` for launch keys.

| No. | Workcell | Task | 能力 · Capability | AC-One | PiPER | L5 | Panda |
|---:|---|---|---|---:|---:|---:|---:|
| 1 | [RJ45 Ethernet cable · RJ45 网线](https://milli-project.github.io/#workcells/1/0/ac/head) | Connect port 5 · 接入 5 号口 | insertion, locking, inspection | 20 | 20 | 20 | 20 |
| 2 | [USB-C power · USB-C 供电](https://milli-project.github.io/#workcells/2/0/ac/head) | Power the board · 连接板端电源 | insertion | 38 | 18 | 18 | 18 |
| 3 | [USB-A instrument port · USB-A 仪器接线](https://milli-project.github.io/#workcells/3/0/ac/head) | Connect the instrument · 连接采集仪 | insertion | 38 | 18 | 18 | 18 |
| 4 | [M3 screw and hex key · M3 螺钉与扳手](https://milli-project.github.io/#workcells/4/0/ac/head) | Half insertion · 半插 | insertion | 20 | – | – | – |
| 5 | [M3 screw and hex key · M3 螺钉与扳手](https://milli-project.github.io/#workcells/4/0/ac/head) | Drive · 拧紧 | insertion, locking | 20 | – | – | – |
| 6 | [M3 screw and hex key · M3 螺钉与扳手](https://milli-project.github.io/#workcells/4/0/ac/head) | Loosen · 反拧 | loosening | 4 | – | – | – |
| 7 | [M3 screw and hex key · M3 螺钉与扳手](https://milli-project.github.io/#workcells/4/0/ac/head) | Return parts · 归位 | mounting | 4 | – | – | – |
| 8 | [M3 screw and hex key · M3 螺钉与扳手](https://milli-project.github.io/#workcells/4/0/ac/head) | Full cycle · 完整装拆 | mounting, insertion, locking, loosening | 20 | – | – | – |
| 9 | [ICSP pin header · ICSP 排针](https://milli-project.github.io/#workcells/5/0/ac/head) | Seat all six pins · 六针穿孔 | mounting, insertion | 42 | 29 | 28 | 23 |
| 10 | [FFC flip lock · FFC 翻盖排线](https://milli-project.github.io/#workcells/6/0/ac/head) | Lock a ribbon cable · 锁紧排线 | insertion, locking, inspection | 20 | – | – | – |
| 11 | [M.2 storage module · M.2 存储模组](https://milli-project.github.io/#workcells/7/0/ac/head) | Mount an M.2 2280 · 安装存储模组 | mounting, insertion, locking | 20 | – | – | – |
| 12 | [DIN rail relay · DIN 导轨继电器](https://milli-project.github.io/#workcells/8/0/ac/head) | Mount relay K05 · 安装 K05 继电器 | mounting, locking, inspection | 20 | – | – | – |
| 13 | [Spring terminal · 弹簧端子](https://milli-project.github.io/#workcells/9/0/ac/head) | Connect a ferrule · 端子接线 | insertion, locking, inspection | 20 | – | – | – |
| 14 | [Spring terminal · 弹簧端子](https://milli-project.github.io/#workcells/9/0/ac/head) | Connect and disconnect · 接入与拆线 | insertion, locking, loosening, inspection | 20 | – | – | – |
| 15 | [Bearing and circlip · 轴承与挡圈](https://milli-project.github.io/#workcells/10/0/ac/head) | Seat, lock and pull · 落座、锁止与拉验 | mounting, insertion, locking, inspection | 20 | – | – | – |
| 16 | [Bearing and circlip · 轴承与挡圈](https://milli-project.github.io/#workcells/10/0/ac/head) | Seat the bearing · 轴承落座 | mounting, insertion | 20 | – | – | – |
| 17 | [Bearing and circlip · 轴承与挡圈](https://milli-project.github.io/#workcells/10/0/ac/head) | Fit the circlip · 安装挡圈 | mounting, insertion, locking | 20 | – | – | – |
| 18 | [Piston O-ring · 活塞 O 形圈](https://milli-project.github.io/#workcells/11/0/ac/head) | Install the seal · 装入环槽 | mounting | 20 | – | – | – |
| 19 | [Piston O-ring · 活塞 O 形圈](https://milli-project.github.io/#workcells/11/0/ac/head) | Transfer to cone · 转移到导锥 | mounting | 20 | – | – | – |
| 20 | [Piston O-ring · 活塞 O 形圈](https://milli-project.github.io/#workcells/11/0/ac/head) | Offset installation · 偏置装配 | mounting | 20 | – | – | – |
| 21 | [Lens and retaining ring · 镜片与压圈](https://milli-project.github.io/#workcells/12/0/ac/head) | Mount and preload · 安装与预紧 | mounting, locking | 20 | – | – | – |
| 22 | [Lens and retaining ring · 镜片与压圈](https://milli-project.github.io/#workcells/12/0/ac/head) | Seat the lens · 镜片落座 | mounting | 20 | – | – | – |
| 23 | [Wiring harness · 线束走线](https://milli-project.github.io/#workcells/13/0/ac/head) | Route and pull · 走线与拉验 | mounting, locking, inspection | 20 | – | – | – |
| 24 | [Wiring harness · 线束走线](https://milli-project.github.io/#workcells/13/0/ac/head) | Secure three clips · 固定三扣 | mounting, locking | 20 | – | – | – |
| 25 | [Wiring harness · 线束走线](https://milli-project.github.io/#workcells/13/0/ac/head) | Route in order · 按顺序走线 | mounting, locking | 20 | – | – | – |
| 26 | [Calibration slide · 标定玻片](https://milli-project.github.io/#workcells/14/0/ac/head) | Load and return · 上片与归还 | mounting, insertion, locking, loosening | 20 | – | – | – |
| 27 | [Calibration slide · 标定玻片](https://milli-project.github.io/#workcells/14/0/ac/head) | Extract one slide · 单片取出 | mounting, preparation | 20 | – | – | – |
| 28 | [Calibration slide · 标定玻片](https://milli-project.github.io/#workcells/14/0/ac/head) | Place on stage · 放入载台 | mounting | 20 | – | – | – |
| 29 | [Calibration slide · 标定玻片](https://milli-project.github.io/#workcells/14/0/ac/head) | Guide under clamp · 压夹导入 | mounting, insertion, locking | 20 | – | – | – |
| 30 | [Two-pin gauge · 双销检具](https://milli-project.github.io/#workcells/15/0/ac/head) | Seat and probe · 定位与触测 | mounting, insertion, inspection | 20 | – | – | – |
| 31 | [Two-pin gauge · 双销检具](https://milli-project.github.io/#workcells/15/0/ac/head) | Lift the bridge · 提起桥板 | mounting, preparation | 20 | – | – | – |
| 32 | [Two-pin gauge · 双销检具](https://milli-project.github.io/#workcells/15/0/ac/head) | Engage the tall pin · 套入长销 | insertion | 20 | – | – | – |
| 33 | [Two-pin gauge · 双销检具](https://milli-project.github.io/#workcells/15/0/ac/head) | Seat on both pins · 双销落座 | mounting, insertion | 20 | – | – | – |

[Detailed checks](../runner/data/metrics.csv) · [Task IDs](../runner/data/dimensions.csv) · [Cameras](../runner/data/camera-map.csv) · [Registered starts](../runner/data/index.csv)
