# door_prealign：窄门预判 + 预对正（ROS 2 Humble / Nav2）

FW-mid 四轮四转底盘（官方尺寸 680 × 550 mm，Nav2 车身轮廓 = 实车 680 × 550 mm + 每边 1 cm；2026-10-16 前是 700 × 600）用。
**开车始终由 Nav2 负责**（Smac Lattice 规划 + MPPI 控制），本包不发任何速度指令，只决定"怎么把目标交给 Nav2"。

## 它做什么

rviz 的 "2D Goal Pose" 发到 `/goal_pose_raw`，本节点：

1. 请 Nav2 规划器先算一条到目标的路线（只算不走）。
2. 取全局代价地图（静态地图 + 实时障碍），沿路线找车前方的窄门：
   形态学清理 → 每个路线点左右扇形射线找两侧边界 → 门内中线（骨架）→ 门宽、门轴（门所在墙的走向的法向）、门洞入口/出口。
3. **窄门（< 1.2 m）一律**分两段导航（min_turn_deg 0；> 0 时只对来向与门轴相差超过它的门；2026-10-16 实车 45° → 20° → 0）：
   - 第一段：开到门前摆正点（门轴线上、门前 0.6~1.2 m）。按车速加提前量判断"越线"，越线即取消；
     冲过头 / 停早了超过 5 cm 用 Nav2 BackUp / DriveOnHeading 修正。
   - 转身：Nav2 Spin 原地转到门轴方向（Spin 用"最新可用"定位，不受定位滞后影响）。
   - 第二段：navigate_through_poses [出门点, 目标]，车已对正，直着穿门。
   - 中途任何一步失败 → 退回普通导航（直接把目标交给 Nav2）。
4. 其它情况（没有窄门，或门前放不下摆正点）：照常 navigate_to_pose。正面门靠代价地图"平缓山谷"（膨胀 1.2 m / 3.0）
   + MPPI CostCritic，Nav2 自己会在门前对正、走中间。

rviz：`/door_prealign/markers` 显示认出的门（宽度）和摆正点/出门点。

## 用法

`fw_mid_nav` 的 `navigation.launch.py` 已包含本节点：

```bash
ros2 launch fw_mid_nav fw_mid.launch.py                         # 默认开
ros2 launch fw_mid_nav fw_mid.launch.py door_prealign:=false    # 关（只转发目标，等于没有这个功能）
```

单独启动（Nav2 已在跑时）：`ros2 launch door_prealign door_prealign.launch.py`

参数见 `config/door_prealign.yaml`。

## 依赖的 Nav2 配置（在 fw_mid_nav/config/nav2_params.yaml）

- 全局 / 局部代价地图膨胀 1.2 m、cost_scaling_factor 3.0（平缓"山谷"）
- MPPI 避障打分 CostCritic（替换 ObstaclesCritic）
- behavior_server 有 spin / backup / drive_on_heading 三个插件；spin 收尾 0.1 rad/s
- 多点导航行为树只在路线失效或目标改变时重新规划

## 仿真验证（2026-10-16，见 robot_handoff/tests/door_sim）

真实 Nav2 规划器 / 控制器 + 运动学"假车"；墙用矩形精确描述，按车身矩形算离墙距离。

| 场景（每格 3 次 × 5 种门宽 0.70~1.00 m） | 现配置 | 本方案 |
|---|---|---|
| 正面门（门中心偏 0.6 m） | 15/15 | 15/15 |
| 走廊侧门（左转 90° 进门） | **0/15** | **15/15** |
| 碰撞 | 0 | 0 |

按 10-14 录包里真车实测标定的假车（起步 0.6 s、原地转起转 1 s、零速后 0.28 s 才减速、0.8 s 指令保持、
定位 10 Hz 滞后 0.3 s），端到端（rviz 目标 → 本节点 → 行为树 → Nav2）：

| 场景 | 现配置 | 本方案 |
|---|---|---|
| 侧门 0.70 / 0.75 / 0.80 m（各 2 次） | 0.80 m：失败且蹭门框 | **6/6**，进门横偏 ≤ 1 cm、斜 ≤ 3.2° |
| 正面门 0.70 / 0.80 m | 成功 | 成功（斜 6~9°） |

调过的几处真车适配：转身用 Spin 不用 RotationShim（定位滞后时 RotationShim 会把原地转交给 MPPI）；越线按车速加提前量；
停车误差 < 5 cm 不修（修反而越修越偏）；Spin 收尾 0.1 rad/s（少转过头）。

已知限制：门框很薄而且路线斜着穿（> ~15°）时认不出门 → 交给 Nav2 直接走（与没有本功能时一样）。

## 2026-10-16 实车首测（改 20° 的原因）

0.81 m 门、来向斜约 30°（当时 < 45° 算正面门，交给 Nav2）：Smac 路线门前 1 m 还斜 30°、最后 0.3 m 才摆正；
底盘行驶中转动指令 < ~2°/s 完全不执行（实测死区），MPPI 的小修正全被吃掉 → 车斜着到门口，规划器找不到路线、Spin 碰门框，两次都卡在门口。
