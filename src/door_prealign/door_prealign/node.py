#!/usr/bin/env python3
"""窄门预判 + 预对正（实车节点，2026-10-16）

rviz 的 "2D Goal Pose" 发到 /goal_pose_raw → 本节点：
  1. 请 Nav2 规划器先算一条到目标的路线（compute_path_to_pose，只算不走）；
  2. 取全局代价地图（静态地图 + 实时障碍），用 door_prealign.core 沿路线找车前方的窄门
     （形态学清理 → 两侧边界 → 门内中线(骨架) → 门宽 / 门轴 / 门洞入口出口）；
  3. 有窄门、而且要转身才能进（来向与门轴相差 > min_turn_deg，默认 45°，如走廊侧门）：【两段导航】
       第一段 navigate_to_pose → 门前摆正点（朝向 = 来向，直着开过去不提前转弯）。出发时车头偏离摆正点方向 > pre_spin_deg
              （如掉头回程）就先用 Spin 原地转过去再开（2026-10-16 仿真：掉头时 MPPI 的小转向被底盘死区吃掉 → 10 s 没进展判失败；
              实车回程则是边走边转甩偏 20 cm 斜进门）。发给 Nav2 的目标沿来向往前多放 0.3 m，
              本节点 20 Hz 盯着车：车沿来向越过真正的摆正点、而且左右偏不超过 stage_lat_tol 就取消这一段
              （2026-10-16 仿真：掉头甩偏时车在偏 0.5 m 处"越线"被叫停，随后判没到 → 放弃预对正卡门；偏了就继续开到目标）；停稳 1 s 后若冲过头 > 2 cm，
              用 Nav2 的 BackUp 直线后退回摆正点、停早了用 DriveOnHeading 往前补（都带碰撞检查）。越线判断按车速（/odom）
              加提前量，补偿定位滞后和刹车延迟。这一段用本包 config/navigate_staging.xml（不做原地转圈等恢复）
       转身   用 Nav2 的 Spin 原地转到门轴方向（Spin 取"最新可用"的定位，不受定位滞后影响；RotationShim 在定位滞后时
              查不到"此刻"的位姿，会悄悄把原地转交给 MPPI，实车 10-14 日志里的 Extrapolation Error 就是它）
       第二段 navigate_through_poses → [出门点, 目标]：车已对正，直着穿门
     第一段没判"到达"但车已在摆正点 0.3 m 内 → 照样走第二段；没到 → 先重试第一段 stage_retries 次，还不行才退回普通导航。
     没有窄门，或是正面门（不用转身）：照常 navigate_to_pose（平缓"山谷"代价地图 + CostCritic 会让车在门前对正、走中间）。
开车始终由 Nav2（Smac Lattice + MPPI）负责，避障一直有效；本节点不发任何速度指令。
rviz：/door_prealign/markers 显示认出的门（宽度）和摆正点/出门点；/door_prealign/goal 记录最终目标（录包用）。
"""
import math
import os
import time

import numpy as np
import rclpy
import rclpy.executors
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateThroughPoses, NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from door_prealign.core import ObstacleGrid, _rotation_clear, approach_yaw, plan_waypoints
from door_prealign.sequencer import DoorSequencer


class DoorPrealign(Node):
    def __init__(self):
        super().__init__("door_prealign")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.enabled = bool(p("enabled", True))
        self.width_thresh = float(p("width_thresh", 1.2))     # 路线上比这窄的地方当"窄门"
        self.min_ahead = float(p("min_ahead", 0.8))           # 门入口离车不到这么远就不加（来不及摆正）
        self.margin = float(p("margin", 0.08))                # 摆正点（含原地转身）/出门点车身离障碍至少这么多
        self.stage_tol = float(p("stage_fallback_dist", 0.3)) # 摆正段没判到达、但离摆正点这么近 → 照样走下一段
        self.min_turn = float(p("min_turn_deg", 45.0))        # 来向与门轴相差超过这个角度（要转身进门）才预对正；正面门交给 Nav2 直接走
        # 2026-10-21 用户："判定条件变简单"——便宜的粗筛放在最前面：目标离车不到这么远就当"这趟不用管门"，
        # 直接透传给 Nav2（不重建障碍栅格、不算门）。原来每来一个目标都要把整张全局代价地图摊成 numpy 栅格
        # 再逐条路径扫门，那一步是它 40%+ CPU 的来源，而 1.5 m 以内的目标根本来不及摆正、也没必要摆正。
        self.skip_near = float(p("skip_near_m", 1.5))
        self.stop_lead = float(p("stop_lead_time", 0.45))     # 越线提前量 = 车速 × 这个时间（定位滞后 ~0.3 s + 刹车延迟）
        self.correct_min = float(p("correct_min", 0.05))      # 停车位置误差小于这个就不修（真车延迟下，几厘米的后退/前进修正反而越修越偏）
        self.lat_tol = float(p("stage_lat_tol", 0.35))        # 越过摆正线时左右偏超过这个就不叫停（掉头甩出很远时）；10-16 实车 0.15 太严：偏 18/31 cm 没停 → 卡住
        self.stage_retries = int(p("stage_retries", 1))       # 第一段没到摆正点：先重试这么多次，再退回普通导航
        self.pre_spin = math.radians(float(p("pre_spin_deg", 60.0)))  # 第一段出发时车头偏离摆正点方向超过这个 → 先原地转过去
        self.pre_spin_margin = float(p("pre_spin_margin", 0.05))      # 出发处原地转扫过的范围离障碍至少这么多才转
        try:
            default_bt = os.path.join(get_package_share_directory("door_prealign"), "config", "navigate_staging.xml")
        except Exception:
            default_bt = ""
        self.stage_bt = str(p("stage_bt", default_bt))
        # 2026-10-27 降负载（用户："处理 door_prealign"）：TF 监听也改成懒的——原来常驻，空闲时也要处理全车每秒几百条 /tf，
        # 140 上空转 0.32 核。现在和代价地图同生同灭：收到目标才建（每次新建空 Buffer，免得查到 20 s 前的旧位姿），空闲退订时注销
        self.tf = Buffer()
        self._tfl = None
        self.costmap = None
        # 2026-10-21 用户："只有下达指令的那一刻检测，其余时间放弃"——两张代价地图改成**懒订阅**：
        #   平时不订（空转要烧 0.33 核，全在这两条订阅上：全局 865x958 = 83 万格，rclpy 每条消息
        #   都把这 83 万个数字摊成 Python 列表），收到目标才订，空闲 costmap_idle_drop_s 秒后自动退订。
        self.local_costmap = None
        self._cost_subs = []
        self._goal_t = 0.0
        self._wait_n = 0
        self.idle_drop_s = float(p("costmap_idle_drop_s", 20.0))
        self.create_timer(1.0, self._drop_costmap_when_idle)
        self.create_subscription(PoseStamped, "/goal_pose_raw", self.on_goal, 10)
        # 2026-10-16：外部取消（网页急停 / 取消导航）：作废当前目标，预判不再接着走下一步（否则动作被取消会被当成"这步失败"→ 退回导航又开走）
        from std_msgs.msg import Empty
        self.create_subscription(Empty, "/door_prealign/cancel", self.on_cancel, 10)
        # 10-17：rviz / 网页 / 别的程序直接取消 Nav2 动作（不经 /door_prealign/cancel）也要当成"人叫停"。
        # 本机测试：旧版把这种取消当成"已到摆正点"→ 后退、转身、开第 2 段，又开了 7.3 m 到终点。
        # 所以记下自己发过取消的动作（越线叫停、换目标），结果是"被取消"而不在这里面的，就是外部叫停：整个目标作废
        self.own_cancel = set()
        self.goal_pub = self.create_publisher(PoseStamped, "/door_prealign/goal", 10)
        self.mk_pub = self.create_publisher(MarkerArray, "/door_prealign/markers", 10)
        self.plan_ac = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.nav_ac = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.thr_ac = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.backup_ac = ActionClient(self, BackUp, "backup")
        self.drive_ac = ActionClient(self, DriveOnHeading, "drive_on_heading")
        self.spin_ac = ActionClient(self, Spin, "spin")
        self.odom_v = 0.0
        # 2026-10-21：/odom（76 Hz）也改成懒订阅——只有下命令、真要用它算刹车提前量时才订，见 _ensure_costmap_subs()
        self.watch = None           # 第一段进行中：(goal, 段号, 摆正点x, y, 来向)
        self.watch_warned = False   # 本段已报过"越线但偏了"
        self.tries = {}             # 段号 → 已重试次数（新目标清零）
        self.grid = None            # 最近一次预判用的障碍栅格（出发前原地转查空间用）
        # 2026-10-16 v2：每扇门分步执行（掉头→摆正点→转正→修横偏→直穿），见 sequencer.py；v1 = 原来的两段导航
        self.exec_mode = str(p("exec_mode", "v2"))
        self.stage_heading = str(p("stage_heading", "axis"))   # v2 摆正点目标朝向：axis = 门轴（v2.1）；approach = 来向（v1 / v2.0）
        import collections
        self.pose_buf = collections.deque(maxlen=8)    # 20 Hz × 0.4 s
        self.seq = DoorSequencer(self)
        # 10-27 降负载：sample_pose / on_watch 两个 20 Hz 定时器也跟代价地图同生同灭（空闲时它们只是空转，rclpy 每秒白醒 40 次）
        self._fast_timers = []
        self.active = None          # 正在执行的导航 goal handle
        self.pending = None         # 当前目标（新目标来了就换掉，旧回调据此作废）
        self.pending_t = 0.0
        self.legs = []
        self.get_logger().info("窄门预判已启动：rviz 目标请发到 /goal_pose_raw（预判%s）" % ("开" if self.enabled else "关，直接转发"))

    # ---------- 收到目标 ----------
    # ---------- 代价地图：用到才订、空闲就退（2026-10-21） ----------
    def _ensure_costmap_subs(self):
        """收到目标才订阅两张代价地图（有 TRANSIENT_LOCAL 的话，订上就收到最后一张）"""
        self._goal_t = time.time()
        if self._tfl is None:
            self.tf = Buffer()
            self._tfl = TransformListener(self.tf, self)
        if not self._fast_timers:
            self._fast_timers = [self.create_timer(0.05, self.sample_pose), self.create_timer(0.05, self.on_watch)]
        if self._cost_subs:
            return
        self._cost_subs = [
            self.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: setattr(self, "costmap", m),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                reliability=ReliabilityPolicy.RELIABLE)),
            # v2.3：按雷达实时看到的门洞中心对正（局部代价地图，odom 系）——地图上的门中心和实时观测会差几厘米（定位噪声 / 地图误差）
            self.create_subscription(OccupancyGrid, "/local_costmap/costmap",
                                     lambda m: setattr(self, "local_costmap", m), 2),
            # 刹车提前量要用车速：/odom 76 Hz，平时订着也白订
            self.create_subscription(Odometry, "/odom",
                                     lambda m: setattr(self, "odom_v", m.twist.twist.linear.x), 10),
        ]
        self.get_logger().info("收到目标：开始订阅代价地图和里程计（平时不订）")

    def _drop_costmap_when_idle(self):
        """空闲超过 idle_drop_s 秒就退订，把 CPU 和内存还回去（空转那 0.33 核就是这么省掉的）"""
        if not self._cost_subs or self.pending is not None or self.active is not None:
            return
        if time.time() - self._goal_t < self.idle_drop_s:
            return
        for s in self._cost_subs:
            self.destroy_subscription(s)
        self._cost_subs = []
        self.costmap = self.local_costmap = None
        self.grid = None
        self.odom_v = 0.0
        if self._tfl is not None:
            self._tfl.unregister()
            self._tfl = None
        for t in self._fast_timers:
            self.destroy_timer(t)
        self._fast_timers = []
        self.get_logger().info("空闲 %.0f 秒：退订代价地图、里程计和 TF（不再占 CPU）" % self.idle_drop_s)

    def on_goal(self, goal):
        goal.header.frame_id = goal.header.frame_id or "map"
        # 2 秒内重复收到一模一样的目标（重发/连点）→ 忽略，不打断正在进行的预判和导航
        now = self.get_clock().now().nanoseconds * 1e-9
        old = self.pending
        if old is not None and now - self.pending_t < 2.0:
            dq = abs(old.pose.orientation.z - goal.pose.orientation.z) + abs(old.pose.orientation.w - goal.pose.orientation.w)
            if math.hypot(old.pose.position.x - goal.pose.position.x, old.pose.position.y - goal.pose.position.y) < 0.01 and dq < 0.01:
                return
        self._ensure_costmap_subs()            # 2026-10-21：这一刻才去订两张代价地图
        self.pending_t = now
        self.goal_pub.publish(goal)
        self.pending = goal
        self.legs = []
        self.tries = {}
        self.seq.cancel()
        self.watch = None
        if self.active is not None:            # 先取消正在执行的（Nav2 不允许两种导航同时跑）
            self.cancel_own(self.active).add_done_callback(lambda _: self.plan(goal))
            self.active = None
        else:
            self.plan(goal)

    def finish_goal(self, goal):
        """目标走完（成功 / 失败 / 发不出去）：清掉 pending，空闲 idle_drop_s 秒后才能退订代价地图、odom、TF。
        2026-10-28：原来只有"取消"会清 pending，走完的目标一直挂着 → 收到过一次目标就永远订着，空闲也占 35% 核"""
        if goal is self.pending:
            self.pending = None
            self.active = None
            self.watch = None
            self._goal_t = time.time()

    def on_cancel(self, _):
        self.pending = None
        self.watch = None
        self.seq.cancel()
        if self.active is not None:
            self.cancel_own(self.active)
            self.active = None
        self.get_logger().info("收到取消：窄门预判停止当前目标")

    def cancel_own(self, gh):
        """自己取消一个动作（越线叫停 / 换目标 / 作废）：记下来，结果回来时不当成外部叫停"""
        self.own_cancel.add(bytes(gh.goal_id.uuid))
        return gh.cancel_goal_async()

    def external_cancel(self, gh, status):
        """动作结果是"被取消"、但不是自己取消的 → 外部叫停：作废当前目标，返回 True（调用处直接 return，不重试、不走下一步）"""
        if status != GoalStatus.STATUS_CANCELED or gh is None:
            return False
        if bytes(gh.goal_id.uuid) in self.own_cancel:
            self.own_cancel.discard(bytes(gh.goal_id.uuid))
            return False
        if self.pending is not None:
            self.get_logger().warning("导航被外部取消（rviz / 网页 / 其它程序）：窄门预判停止当前目标，不重试、不接着走")
        self.pending = None
        self.watch = None
        self.seq.cancel()
        self.active = None
        return True

    def plan(self, goal):
        if goal is not self.pending:
            return
        # 2026-10-21：懒订阅刚建好时，最后一张代价地图可能还没到（10-27 起 TF 也是刚建的）→ 等一拍再规划（最多 3 次，
        # 等不到就按普通导航走，不卡住）。只有刚开机/空闲退订后的第一个目标会走到这里。
        if self.enabled and self._cost_subs and (self.costmap is None or not self.tf.can_transform("map", "base_link", rclpy.time.Time())):
            self._wait_n += 1
            if self._wait_n <= 3:
                self.later(0.4, lambda: self.plan(goal))
                return
        self._wait_n = 0
        if not self.enabled or not self.plan_ac.wait_for_server(timeout_sec=2.0):
            return self.start_legs(goal, [])
        g = ComputePathToPose.Goal()
        g.goal, g.planner_id, g.use_start = goal, "GridBased", False
        self.plan_ac.send_goal_async(g).add_done_callback(lambda f: self.on_plan_accepted(f, goal))

    def on_plan_accepted(self, f, goal):
        gh = f.result()
        if not gh.accepted:
            return self.start_legs(goal, [])
        gh.get_result_async().add_done_callback(lambda r: self.on_plan(r, goal))

    def on_plan(self, r, goal):
        if goal is not self.pending:
            return
        res = r.result()
        legs = []
        try:
            path = res.result.path
            if res.status == GoalStatus.STATUS_SUCCEEDED and len(path.poses) > 5 and self.costmap is not None:
                xy = np.array([[q.pose.position.x, q.pose.position.y] for q in path.poses])
                t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
                robot = (t.transform.translation.x, t.transform.translation.y)
                # 2026-10-21：粗筛（见 skip_near 的说明）——目标就在车跟前，不做窄门预判，直接导航
                _d = math.hypot(goal.pose.position.x - robot[0], goal.pose.position.y - robot[1])
                if _d < self.skip_near:
                    self.get_logger().info("目标离车 %.2f m < %.1f m：不做窄门预判，直接导航" % (_d, self.skip_near))
                    self.start_legs(goal, [])
                    return
                m = self.costmap
                grid = ObstacleGrid(m.data, m.info.width, m.info.height, m.info.resolution,
                                    m.info.origin.position.x, m.info.origin.position.y)
                self.grid = grid
                wps, doors = plan_waypoints(grid, xy, robot, width_thresh=self.width_thresh,
                                            min_ahead=self.min_ahead, margin=self.margin, min_turn_deg=self.min_turn)
                for d in doors:
                    self.get_logger().info("路线上有窄门：宽 %.2f m，入口中心 (%.2f, %.2f)，门轴 %.0f°"
                                           % (d.width, d.center[0], d.center[1], math.degrees(d.axis_yaw)))
                vias = []
                for i in range(0, len(wps) - 1, 2):
                    sx, sy, _ = wps[i]
                    app = approach_yaw(xy, (sx, sy))
                    for ext in (0.3, 0.2, 0.1, 0.0):   # 发给 Nav2 的目标沿来向往前多放（放不下就少放）
                        vx, vy = sx + ext * math.cos(app), sy + ext * math.sin(app)
                        if grid.footprint_clearance(vx, vy, app) >= 0.05:
                            break
                    legs.append(("stage", vias + [(vx, vy, app)], (sx, sy, app, wps[i][2])))
                    vias = [wps[i + 1]]
                if legs:
                    legs.append(("final", vias))
                self.show(doors, wps)
                if self.exec_mode == "v2" and legs:
                    v2 = []
                    for k, d in enumerate(doors):
                        st, ex = wps[2 * k], wps[2 * k + 1]
                        lg = legs[k]
                        if self.stage_heading == "axis":
                            # v2.1：摆正点目标朝门轴、放在门轴线上（往前多放一点，放不下少放）→ 规划器自己排"到这儿正好对正"的路线，
                            # 到摆正线时多半已经对正，可以不停车直穿
                            ax = d.axis_yaw
                            for ext in (0.3, 0.2, 0.1, 0.0):
                                vx, vy = st[0] + ext * math.cos(ax), st[1] + ext * math.sin(ax)
                                if grid.footprint_clearance(vx, vy, ax) >= 0.05:
                                    break
                            # 越线判断仍按来车方向（侧门：车沿走廊开来，按门轴方向判"越线"会一开始就算越线，10-16 本机侧门 0/3）
                            v2.append(dict(stage=(st[0], st[1]), app=lg[2][2], axis=ax, center=d.center, exit=(ex[0], ex[1]), nav_goal=(vx, vy, ax),
                                           exit_center=d.exit_center, width=d.width))
                        else:
                            v2.append(dict(stage=(st[0], st[1]), app=lg[2][2], axis=d.axis_yaw, center=d.center,
                                           exit=(ex[0], ex[1]), nav_goal=lg[1][-1]))
                    return self.seq.start(goal, v2)
        except Exception as exc:  # noqa: BLE001  预判出任何问题都退回普通导航
            self.get_logger().warn("预判失败，按普通导航走：%s" % exc)
            legs = []
        self.start_legs(goal, legs)

    # ---------- v2 执行器用的小工具 ----------
    def robot_pose(self, avg=False):
        """avg=True：最近 0.4 s 的位姿取平均（停稳后用，压定位噪声）"""
        if avg and len(self.pose_buf) >= 3:
            xs = [p[0] for p in self.pose_buf]; ys = [p[1] for p in self.pose_buf]
            c = sum(math.cos(p[2]) for p in self.pose_buf); sn = sum(math.sin(p[2]) for p in self.pose_buf)
            return sum(xs) / len(xs), sum(ys) / len(ys), math.atan2(sn, c)
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def sample_pose(self):
        # 2026-10-21 用户："只有下达指令的那一刻检测，其余时间放弃"——没有目标时这 20 Hz 的 TF 查询一次都不做
        if self.pending is None:
            return
        try:
            self.pose_buf.append(self.robot_pose())
        except Exception:  # noqa: BLE001
            pass

    def later(self, sec, fn):
        def once():
            tm.cancel()
            fn()
        tm = self.create_timer(sec, once)

    def stage_bt_file(self):
        return self.stage_bt if os.path.isfile(self.stage_bt) else ""

    def rotation_clear(self, x, y, yaw, want):
        return self.grid is not None and _rotation_clear(self.grid, x, y, yaw, want, self.pre_spin_margin)

    # ---------- 一段一段发给 Nav2 ----------
    def pose(self, x, y, yaw, stamp):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = "map", stamp
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def start_legs(self, goal, legs):
        if goal is not self.pending:
            return
        self.legs = legs or [("final", [])]
        self.send_leg(goal, 0)

    def send_leg(self, goal, i, allow_spin=True):
        if goal is not self.pending:
            return
        kind, stops = self.legs[i][0], self.legs[i][1]
        if kind == "stage" and allow_spin and self.pre_spin > 0 and self.pre_spin_toward(goal, i, stops[-1]):
            return                                  # 先原地转，转完再回到这里（allow_spin=False）
        st = goal.header.stamp
        poses = [self.pose(*s, st) for s in stops] + ([goal] if kind == "final" else [])
        bt = self.stage_bt if kind == "stage" and os.path.isfile(self.stage_bt) else ""
        if len(poses) == 1:
            g = NavigateToPose.Goal()
            g.pose, g.behavior_tree = poses[0], bt
            ac = self.nav_ac
        else:
            g = NavigateThroughPoses.Goal()
            g.poses, g.behavior_tree = poses, ""
            ac = self.thr_ac
        if not ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("bt_navigator 不可用")
            return self.finish_goal(goal)
        what = {"stage": "第 %d 段：到门前摆正点 (%.2f, %.2f) 停下" % (i + 1, poses[-1].pose.position.x, poses[-1].pose.position.y),
                "final": ("第 %d 段：穿门到目标" % (i + 1)) if len(self.legs) > 1 else "直接导航到目标"}[kind]
        self.get_logger().info(what)
        ac.send_goal_async(g).add_done_callback(lambda f: self.on_leg_accepted(f, goal, i))

    def pre_spin_toward(self, goal, i, target):
        """车头偏离 target 方向超过 pre_spin 且原地转空间够 → 发 Spin，转完再发这一段；返回是否已发 Spin"""
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
            x, y = t.transform.translation.x, t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return False
        if math.hypot(target[0] - x, target[1] - y) < 0.5:
            return False
        want = math.atan2(target[1] - y, target[0] - x)
        d = math.atan2(math.sin(want - yaw), math.cos(want - yaw))
        if abs(d) <= self.pre_spin:
            return False
        if self.grid is None or not _rotation_clear(self.grid, x, y, yaw, want, self.pre_spin_margin):
            self.get_logger().info("车头偏摆正点 %.0f°，但原地转空间不够，交给 Nav2 边走边转" % math.degrees(d))
            return False
        if not self.spin_ac.wait_for_server(timeout_sec=2.0):
            return False
        self.get_logger().info("车头偏摆正点 %.0f°，先原地转过去" % math.degrees(d))
        g = Spin.Goal()
        g.target_yaw = float(d)
        g.time_allowance.sec = 40

        def done(r, gh):
            if goal is not self.pending or self.external_cancel(gh, r.result().status):
                return

            def once():
                tm.cancel()
                if goal is self.pending:
                    self.send_leg(goal, i, allow_spin=False)
            tm = self.create_timer(0.5, once)

        def accepted(f):
            gh = f.result()
            if not gh.accepted:
                return self.send_leg(goal, i, allow_spin=False)
            self.active = gh
            gh.get_result_async().add_done_callback(lambda r: done(r, gh))
        self.spin_ac.send_goal_async(g).add_done_callback(accepted)
        return True

    def on_leg_accepted(self, f, goal, i):
        gh = f.result()
        if goal is not self.pending:          # 期间又来了新目标：这一段作废
            if gh.accepted:
                self.cancel_own(gh)
            return
        if not gh.accepted:
            self.get_logger().warn("bt_navigator 拒绝了第 %d 段" % (i + 1))
            return self.finish_goal(goal)
        self.active = gh
        if self.legs[i][0] == "stage":
            sx, sy, app, _ = self.legs[i][2]
            self.watch, self.watch_warned = (goal, i, sx, sy, app), False
        gh.get_result_async().add_done_callback(lambda r: self.on_leg_done(r, goal, i, gh))

    def robot_xy(self):
        t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y

    def on_watch(self):
        """第一段进行中：车沿来向越过真正的摆正点（差 < 2 cm）就取消这一段"""
        if self.watch is None:
            return
        goal, i, sx, sy, app = self.watch
        if goal is not self.pending:
            self.watch = None
            return
        try:
            x, y = self.robot_xy()
        except Exception:
            return
        if (x - sx) * math.cos(app) + (y - sy) * math.sin(app) >= -(0.02 + abs(self.odom_v) * self.stop_lead):
            lat = -(x - sx) * math.sin(app) + (y - sy) * math.cos(app)
            if abs(lat) > self.lat_tol:          # 越线了但偏在一边：不叫停，Nav2 会接着开到往前多放的目标
                if not self.watch_warned:
                    self.watch_warned = True
                    self.get_logger().info("越过摆正线但偏了 %.0f cm，不停，接着开" % (lat * 100))
                return
            self.watch = None
            self.get_logger().info("已到门前摆正点，停车")
            if self.active is not None:
                self.cancel_own(self.active)   # 结果回调里会看到"被取消"，再走后退/第二段

    def after_stage(self, goal, i):
        """第一段结束：停稳 1 s → 冲过头就 BackUp、停早了就 DriveOnHeading → 停稳 0.5 s → Spin 转到门轴 → 第二段"""
        sx, sy, app, axis = self.legs[i][2]

        def later(sec, fn):
            def once():
                tm.cancel()
                if goal is self.pending:
                    fn()
            tm = self.create_timer(sec, once)

        def run_action(ac, g, then):
            if not ac.wait_for_server(timeout_sec=2.0):
                return then()

            def on_result(r, gh):
                if goal is self.pending and not self.external_cancel(gh, r.result().status):
                    later(0.5, then)

            def on_accept(f):
                gh = f.result()
                if not gh.accepted:
                    return then()
                self.active = gh
                gh.get_result_async().add_done_callback(lambda r: on_result(r, gh))
            ac.send_goal_async(g).add_done_callback(on_accept)

        def correct():
            try:
                x, y = self.robot_xy()
                along = (x - sx) * math.cos(app) + (y - sy) * math.sin(app)
            except Exception:
                along = 0.0
            if along > self.correct_min:
                self.get_logger().info("冲过摆正点 %.0f cm，后退回去" % (along * 100))
                g = BackUp.Goal()
                g.target.x, g.speed = float(along), 0.05
                g.time_allowance.sec = 15
                return run_action(self.backup_ac, g, turn)
            if along < -self.correct_min:
                self.get_logger().info("离摆正点还差 %.0f cm，往前补" % (-along * 100))
                g = DriveOnHeading.Goal()
                g.target.x, g.speed = float(-along), 0.05
                g.time_allowance.sec = 15
                return run_action(self.drive_ac, g, turn)
            turn()

        def turn():
            try:
                t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                d = math.atan2(math.sin(axis - yaw), math.cos(axis - yaw))
            except Exception:
                d = 0.0
            if abs(d) > 0.05:
                self.get_logger().info("原地转 %.0f° 对准门轴" % math.degrees(d))
                g = Spin.Goal()
                g.target_yaw = float(d)
                g.time_allowance.sec = 30
                return run_action(self.spin_ac, g, lambda: self.send_leg(goal, i + 1))
            self.send_leg(goal, i + 1)

        later(1.0, correct)

    def on_leg_done(self, r, goal, i, gh=None):
        if goal is not self.pending:
            return
        status = r.result().status
        if self.external_cancel(gh, status):
            return
        kind = self.legs[i][0]
        if kind == "final":
            self.get_logger().info("导航结束：%s" % {4: "成功", 5: "被取消", 6: "失败"}.get(status, str(status)))
            return self.finish_goal(goal)
        self.watch = None
        sx, sy, _, _ = self.legs[i][2]
        try:
            x, y = self.robot_xy()
            gap = math.hypot(x - sx, y - sy)
        except Exception:
            gap = 9.9
        if status != GoalStatus.STATUS_SUCCEEDED and gap > self.stage_tol:
            # 不是"越线取消"或到达，而且离摆正点还远（被挡住等）→ 先重试这一段，还不行再退回普通导航
            if self.tries.get(i, 0) < self.stage_retries:
                self.tries[i] = self.tries.get(i, 0) + 1
                self.get_logger().warn("没到门前摆正点（差 %.2f m），再试第 %d 次" % (gap, self.tries[i]))
                return self.send_leg(goal, i)
            self.get_logger().warn("没到门前摆正点（差 %.2f m），改为普通导航" % gap)
            self.legs = [("final", [])]
            return self.send_leg(goal, 0)
        self.after_stage(goal, i)

    # ---------- rviz 显示 ----------
    def show(self, doors, wps):
        ma = MarkerArray()
        clr = Marker()
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)
        now = self.get_clock().now().to_msg()
        for i, d in enumerate(doors):
            t = Marker()
            t.header.frame_id, t.header.stamp, t.ns, t.id = "map", now, "door", i
            t.type, t.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            t.pose.position.x, t.pose.position.y, t.pose.position.z = d.center[0], d.center[1], 0.6
            t.scale.z = 0.25
            t.color.r, t.color.g, t.color.b, t.color.a = 1.0, 0.8, 0.0, 1.0
            t.text = "门 %.2fm" % d.width
            ma.markers.append(t)
        for i, (x, y, yaw) in enumerate(wps):
            a = Marker()
            a.header.frame_id, a.header.stamp, a.ns, a.id = "map", now, "waypoint", i
            a.type, a.action = Marker.ARROW, Marker.ADD
            a.pose = self.pose(x, y, yaw, now).pose
            a.scale.x, a.scale.y, a.scale.z = 0.5, 0.08, 0.08
            a.color.g, a.color.b, a.color.a = 0.9, 1.0, 1.0
            ma.markers.append(a)
        self.mk_pub.publish(ma)


def main():
    rclpy.init()
    n = DoorPrealign()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
