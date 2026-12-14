# FW-mid 本地改动：按运动调整体素消失（2026-10-16）

上游：SteveMacenski/spatio_temporal_voxel_layer **2.3.4**（与机器人上 apt 装的 `ros-humble-spatio-temporal-voxel-layer 2.3.4` 同版本），
源码包 sha256 `53799f7c…aca2`，原样副本在本机 `~/robot_src/stvl_download_20261016/`。
包名不变（`spatio_temporal_voxel_layer`），放进 `~/fw_mid_ws2/src/` 编译后会覆盖 `/opt/ros/humble` 里的同名包。

**所有新功能默认关闭**，关闭时行为与上游完全一样。

## 为什么改

实测（10-16 录包，局部代价地图）：多数障碍格 ~1.8 s 就消失（雷达视野里的"加速消失"在起作用），
但 10~30% 拖到 15 s（`voxel_decay`）——都在雷达看不见的地方（车附近最低一线 −14.4° 以下，离地 0.1~0.47 m，如人腿）。
上游任何版本都不能运行中改 `voxel_decay`，所以改源码。

## 两个功能

1. **按车的运动**（`motion_decay.robot_enabled`）：车**往前开**时，已经落在车后方（车中心后 > `behind_margin`、离车 > `keep_radius`）
   的体素，寿命缩短为 `behind_dist / 车速`（夹在 `min_decay` ~ `voxel_decay`）。车头前方、车身周围、倒车/原地转时照旧——
   盲区里的矮障碍要靠记忆保护到车开过去为止。
2. **按障碍物的运动**（`motion_decay.obstacle_enabled`）：每次标记把新点投到 2D 格（`cell`）、聚团、跟踪。
   一团 ≤ `max_extent`、持续朝一个方向移动（净位移 ≥ max(`min_disp`, 1.2×自身大小)，速度 `min_obst_speed`~`max_obst_speed`，
   直线度 ≥ `straightness`）就是"移动的东西"。它离开某处 ≥ `clear_away` 后，它在那一刻留下的体素
   （同一个 2D 格、标记时间在那一刻 ±`window` 内、之后没被重新标记）立即清掉。
   只清"它移动着到达时才被占上"的格——它来之前就被占着的格（比如人贴着走过的箱子）不清。

## 改动的文件

| 文件 | 改动 |
|---|---|
| `include/.../motion_decay.hpp`, `src/motion_decay.cpp` | 新增：参数、车后体素寿命、移动障碍跟踪（纯 C++，不依赖 ROS） |
| `test/test_motion_decay.cpp` | 新增：单独测试（`g++ -std=c++17 -Iinclude test/test_motion_decay.cpp src/motion_decay.cpp`） |
| `spatio_temporal_voxel_grid.hpp/.cpp` | 标记时收集新点 → 跟踪；清除循环里先清拖尾、再按车运动缩短寿命；4 个接口 |
| `spatio_temporal_voxel_layer.hpp/.cpp` | 读 `motion_decay.*` 参数、订阅里程计（车速）、每周期把车位姿交给网格、运行中可改参数、调试输出 |
| `CMakeLists.txt`, `package.xml` | 加 `motion_decay.cpp`、依赖 `nav_msgs` |

所有改动处都有 `FW-mid local change (2026-10-16)` 注释。逐行对比：`diff -ru ~/robot_src/stvl_download_20261016/extracted/*/spatio_temporal_voxel_layer <本包>`。

## 参数（都在 `<层名>.motion_decay.` 下，除 `cell` 外都能运行中 `ros2 param set` 改）

| 参数 | 默认 | 含义 |
|---|---|---|
| robot_enabled / obstacle_enabled | false / false | 两个功能的开关 |
| debug | false | 每 2 s 打印清除数；发 `<层名>/motion_tracks`（移动障碍的位置+速度箭头） |
| odom_topic | /odom | 车速来源（body x 线速度） |
| keep_radius | 1.0 m | 离车中心这么近的体素不缩短（原地转 0.45 m + 后退 0.3 m + 余量） |
| behind_margin | 0.5 m | 车中心后方超过这么远才算"车已开过" |
| behind_dist / min_decay / min_speed | 0.6 m / 1.0 s / 0.03 m/s | 车后寿命 = 0.6/车速（0.2 m/s → 3 s，0.1 → 6 s） |
| cell / max_extent / min_cells | 0.1 m / 0.8 m / 3 | 聚团格、最大团（更大的如墙不跟踪）、最少格数 |
| min_disp / min_obst_speed / max_obst_speed / straightness | 0.6 m / 0.15 / 2.5 m/s / 0.7 | 认定"在移动" |
| clear_away / clear_delay / window | 0.5 m / 0.4 s / 0.35 s | 拖尾清除条件 |
| robot_exclude | 0.6 m | 离车这么近的团不跟踪（车身/机械臂） |
| track_timeout / history / motion_window / min_span | 0.6 / 3.0 / 1.5 / 0.6 s | 跟踪 |
| streak_gap / arrive_slack | 0.5 / 0.3 s | "来之前就被占着"的判断 |

## 已知限制

- 慢于 0.15 m/s 的移动不算移动（保守，不清）。
- 人贴着墙走（< 0.2 m）会和墙聚成一团，不跟踪（保守，不清）。
- 箱子恰好在人路过的那一刻才第一次被看到、随后又进盲区，可能被当成拖尾清掉（极少见）。
- 上游原有的小问题没动：`operator()` 里 z 的取整用了 `*iter_y` 的符号。
