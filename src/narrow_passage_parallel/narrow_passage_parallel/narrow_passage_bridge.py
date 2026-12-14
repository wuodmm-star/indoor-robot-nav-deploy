#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""窄门通行 v3 → ROS 2 桥接节点（只读，不发 cmd_vel）

作用：把 v3 核心算法接进 ROS 2 图。它订阅机器人的地图、点云、位姿，
      调用 NarrowPassageV3，然后把结果发布成 handoff_manager 需要的 6 个话题。

安全设计：
  * 本节点【没有】 /cmd_vel 发布者，永远不会驱动底盘。
  * 转换失败 / 数据过期一律报 LIDAR_STALE / TF_OR_MAP_UNAVAILABLE，
    下游仲裁器收到非 PASSABLE 会立即停车。
  * 玻璃区默认 fail-closed（GLASS_UNCERTAIN）。

来源说明：栅格投影与坐标变换的写法直接沿用包内
legacy_sensor_adapter_v2/.../ros2_narrow_passage_sensor_node.py（v2，已验证过），
只把核心换成 v3（v3 的 detect_narrow_gate 是 v2 的严格超集），并补齐
staging_reached / exit_clear 两个发布者。

⚠️ 需要在台架上先按 ROS_DOMAIN_ID=97 空跑验证后再接入域 37。
"""

import collections
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener

# ---- 引入 v3 核心 ----
# 既支持作为 ROS 包内的模块运行（相对导入），也支持作为独立脚本/测试运行（同目录绝对导入）
if __package__:
    from .narrow_passage_core_v3 import GateConfig, TemporalObstacleGrid
    from .narrow_passage_supervisor_v3 import NarrowPassageV3
else:
    from narrow_passage_core_v3 import GateConfig, TemporalObstacleGrid
    from narrow_passage_supervisor_v3 import NarrowPassageV3


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NarrowPassageBridge(Node):
    def __init__(self):
        super().__init__("narrow_passage_bridge")

        # ---------- 输入 ----------
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("cloud_topic", "/rslidar_points_scan")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_frame", "map")

        # ---------- 栅格 ----------
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("grid_width", 4.0)     # 横向总宽 m
        self.declare_parameter("max_forward", 3.0)    # 前向深度 m
        self.declare_parameter("min_range", 0.15)     # 太近的点丢掉（车身）
        self.declare_parameter("min_height", 0.10)
        self.declare_parameter("max_height", 2.00)

        # ---------- 算法 ----------
        self.declare_parameter("footprint_width", 0.60)
        self.declare_parameter("side_margin", 0.10)
        # 门洞几何门的判定阈值（v3 核心默认值，可现场调）
        # 注意 min_gate_length 是"两侧墙要连续看到多深"才算一道门：
        #   巷道的墙很长，但门框/栅栏口这种薄墙只有 0.2~0.4 m 深，
        #   默认 0.45 m 会把真实门框判成 NO_GATE（"没有门"→ 放行，最危险）。
        self.declare_parameter("min_gate_length", 0.45)
        self.declare_parameter("min_gate_width", 0.45)
        self.declare_parameter("max_gate_width", 1.60)

        # ---------- 时域确认（散斑剔除）----------
        # 一帧就出现的孤立回波（墙面边缘杂散 / 多径 / 镜面反射）不应算作障碍。
        # 实车实测：门框左墙内面 y≈+0.43，但在 y≈+0.41~0.42 有 5 个杂散点
        # （23 万个点里的 5 个）落进 5cm 格子 [0.40,0.45]，整格被标占据，
        # 把地图本来 17 格(0.85m) 的门洞缩成 15 格(0.75m) → 误判 BLOCKED。
        # 核心自带 TemporalObstacleGrid 正是为此设计：连续 window 帧中
        # 命中 >= min_hits 帧才算确认障碍，把传感器散斑剔除与几何安全分开。
        self.declare_parameter("confirm_window", 4)
        self.declare_parameter("confirm_min_hits", 2)

        # ---------- 多轮投票（2026-10-14 现场要求）----------
        # 逐帧识别会 PASSABLE / NO_GATE 来回抖（实测 NO_GATE 占 2~30%），
        # 导致状态机在接管与丢门之间反复横跳。这里对最近 vote_window 轮的结果投票，
        # 取【出现次数最多】的那个状态作为对外发布的状态；宽度取同状态帧的中位数。
        # "数据不可用"类（LIDAR_STALE / TF_OR_MAP_UNAVAILABLE）不参与投票，直接透传。
        self.declare_parameter("vote_window", 10)      # 投票窗口（轮数，5Hz → 10 轮 = 2s）
        self.declare_parameter("vote_min_frames", 3)   # 少于这么多轮时不投票，用原始值
        self._status_hist = collections.deque(
            maxlen=max(1, int(self.get_parameter("vote_window").value)))
        self._width_hist = collections.deque(
            maxlen=max(1, int(self.get_parameter("vote_window").value)))
        self._last_active_pts = None
        self.vote_window = int(self.get_parameter("vote_window").value)
        self.vote_min_frames = int(self.get_parameter("vote_min_frames").value)

        # ---------- 判定开关（2026-10-14 现场要求：只按净宽判定） ----------
        # 四个都 false = 只看 净宽 >= 要求 就放行。
        # 关掉后不再阻止通行的情况：门内有障碍 / 门内有未知区 /
        # 门前净空带有障碍 / 玻璃区 fail-closed。想恢复严格判定置 true 即可。
        self.declare_parameter("check_obstacle_in_gate", True)
        self.declare_parameter("check_unknown_in_gate", True)
        self.declare_parameter("check_approach", True)
        self.declare_parameter("check_glass", True)
        self.declare_parameter("glass_zones", [1000000.0, 1000000.0, 0.0])  # [x,y,r,...]，空用哨兵
        self.declare_parameter("glass_open_verified", False)  # 除非有已验证检测器，否则必须 false

        # ---------- 判定阈值 ----------
        self.declare_parameter("staging_distance_m", 0.80)   # 到门前多远算"到待行位"
        self.declare_parameter("exit_clear_distance_m", 1.20)  # 尾部净空检查距离
        self.declare_parameter("cloud_timeout_s", 1.00)
        self.declare_parameter("compute_period_s", 0.20)

        g = self.get_parameter
        self.base = str(g("base_frame").value)
        self.map_frame = str(g("map_frame").value)
        self.res = float(g("resolution").value)
        self.width = float(g("grid_width").value)
        self.forward = float(g("max_forward").value)
        self.min_range = float(g("min_range").value)
        self.min_h = float(g("min_height").value)
        self.max_h = float(g("max_height").value)
        self.rows = int(self.forward / self.res)
        self.cols = int(self.width / self.res)

        # v3 算法本体（含时序滤波 / 迟滞 / 4D4T 规划 / 恢复）
        self.algo = NarrowPassageV3(GateConfig(
            resolution=self.res,
            footprint_width=float(g("footprint_width").value),
            side_margin=float(g("side_margin").value),
            min_gate_width=float(g("min_gate_width").value),
            max_gate_width=float(g("max_gate_width").value),
            min_gate_length=float(g("min_gate_length").value),
            max_forward=self.forward,
            check_obstacle_in_gate=bool(g("check_obstacle_in_gate").value),
            check_unknown_in_gate=bool(g("check_unknown_in_gate").value),
            check_approach=bool(g("check_approach").value),
            check_glass=bool(g("check_glass").value),
        ))

        self.confirm = TemporalObstacleGrid(
            window=int(g("confirm_window").value),
            min_hits=int(g("confirm_min_hits").value))
        self.confirmed_mask = None

        self.map_msg = None
        self.cloud_mask = None
        self.rear_clear = None          # 车尾净空（栅格只覆盖前方，这里单独算）
        self.last_cloud = 0.0
        self.last_compute = 0.0
        self.glass_open_verified = False
        self.manual_glass_verified = bool(g("glass_open_verified").value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------- QoS ----------
        sensor_qos = rclpy.qos.qos_profile_sensor_data
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)

        # ---------- 订阅（只读）----------
        self.create_subscription(OccupancyGrid, g("map_topic").value, self.on_map, map_qos)
        self.create_subscription(PointCloud2, g("cloud_topic").value, self.on_cloud, sensor_qos)

        # ---------- 发布：handoff_manager 需要的 6 个 ----------
        self.status_pub = self.create_publisher(String, "/narrow_passage/status", 10)
        self.active_pub = self.create_publisher(Bool, "/narrow_passage/active", 10)
        # 注意：DDS 不允许同一话题名上存在两种类型的发布者。
        # /narrow_passage/width 的规范类型是 String（包内 v2 适配器与烟测都发 String），
        # 所以这里只发 String，形如 "0.950 m"。
        self.width_str_pub = self.create_publisher(String, "/narrow_passage/width", 10)
        self.path_pub = self.create_publisher(Path, "/narrow_passage/reference_path", 10)
        self.staging_pub = self.create_publisher(Bool, "/narrow_passage/staging_reached", 10)
        self.exit_pub = self.create_publisher(Bool, "/narrow_passage/exit_clear", 10)
        # 仅供观察 / rviz
        self.mode_pub = self.create_publisher(String, "/narrow_passage/bridge_mode", 10)

        self.create_timer(float(g("compute_period_s").value), self.compute)
        self.get_logger().info(
            "窄门桥接已启动（只读，无 cmd_vel）：%s + %s，栅格 %dx%d @ %.3f m"
            % (g("map_topic").value, g("cloud_topic").value, self.rows, self.cols, self.res))

    # ------------------------------------------------------------------
    def on_map(self, msg):
        if len(msg.data) == msg.info.width * msg.info.height:
            self.map_msg = msg

    def lookup(self, target, source):
        return self.tf_buffer.lookup_transform(
            target, source, rclpy.time.Time(), timeout=Duration(seconds=0.15))

    def on_cloud(self, msg):
        """把点云投影成 base_link 下的局部障碍栅格。"""
        try:
            tf = self.lookup(self.base, msg.header.frame_id)
            tr = tf.transform.translation
            rot = quat_matrix(tf.transform.rotation)
            raw = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
            if isinstance(raw, np.ndarray) and raw.dtype.names:
                pts = np.column_stack([raw[n] for n in ("x", "y", "z")]).astype(np.float32)
            else:
                pts = np.asarray(list(raw), dtype=np.float32).reshape((-1, 3))
            mask = np.zeros((self.rows, self.cols), dtype=bool)
            if pts.size:
                xyz = pts[:, :3].astype(np.float64) @ rot.T + np.array([tr.x, tr.y, tr.z])
                keep = ((xyz[:, 0] >= self.min_range) & (xyz[:, 0] < self.forward) &
                        (np.abs(xyz[:, 1]) < self.width / 2.0) &
                        (xyz[:, 2] >= self.min_h) & (xyz[:, 2] <= self.max_h))
                rr = (xyz[keep, 0] / self.res).astype(np.int32)
                cc = ((xyz[keep, 1] + self.width / 2.0) / self.res).astype(np.int32)
                np.clip(rr, 0, self.rows - 1, out=rr)
                np.clip(cc, 0, self.cols - 1, out=cc)
                mask[rr, cc] = True

                # 车尾净空：base_link 后方 [-d, -0.05] m、横向 ±0.5 m、高度 0.1~2.0 m 内有回波即为不净空
                d = float(self.get_parameter("exit_clear_distance_m").value)
                rear_hit = ((xyz[:, 0] <= -0.05) & (xyz[:, 0] >= -d) &
                            (np.abs(xyz[:, 1]) <= 0.5) &
                            (xyz[:, 2] >= self.min_h) & (xyz[:, 2] <= self.max_h))
                self.rear_clear = not bool(np.count_nonzero(rear_hit))
            else:
                self.rear_clear = None

            self.cloud_mask = mask
            self.confirmed_mask = self.confirm.update(mask)
            self.last_cloud = time.monotonic()
        except Exception as exc:                                  # noqa: BLE001
            self.get_logger().warn(f"LiDAR 变换/数据不可用: {exc}", throttle_duration_sec=5.0)

    def static_grid(self):
        """把 /map 裁成 base_link 下的 (rows, cols) 局部栅格；未知格填 -1。"""
        msg = self.map_msg
        frame = msg.header.frame_id or self.map_frame
        tf = self.lookup(frame, self.base)
        tr = tf.transform.translation
        yaw = yaw_of(tf.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)

        origin = msg.info.origin
        oyaw = yaw_of(origin.orientation)
        oc, os_ = math.cos(oyaw), math.sin(oyaw)

        x = (np.arange(self.rows) + 0.5) * self.res
        y = (np.arange(self.cols) + 0.5) * self.res - self.width / 2.0
        xx, yy = np.meshgrid(x, y, indexing="ij")
        wx = tr.x + c * xx - s * yy - origin.position.x
        wy = tr.y + s * xx + c * yy - origin.position.y
        mx = (oc * wx + os_ * wy) / msg.info.resolution
        my = (-os_ * wx + oc * wy) / msg.info.resolution
        ix = np.floor(mx).astype(int)
        iy = np.floor(my).astype(int)
        valid = (ix >= 0) & (iy >= 0) & (ix < msg.info.width) & (iy < msg.info.height)
        out = np.full((self.rows, self.cols), -1, dtype=np.int16)
        data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        out[valid] = data[iy[valid], ix[valid]]
        return out, (tr.x, tr.y, yaw)

    def glass_mask(self):
        """按 glass_zones（map 系 [x,y,r,...]）生成局部栅格内的玻璃区掩码。"""
        zones = list(self.get_parameter("glass_zones").value)
        if not zones or len(zones) % 3 != 0:
            return None
        try:
            grid, (px, py, yaw) = self.static_grid()
        except Exception:                                          # noqa: BLE001
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        x = (np.arange(self.rows) + 0.5) * self.res
        y = (np.arange(self.cols) + 0.5) * self.res - self.width / 2.0
        xx, yy = np.meshgrid(x, y, indexing="ij")
        wx = px + c * xx - s * yy
        wy = py + s * xx + c * yy
        mask = np.zeros((self.rows, self.cols), dtype=bool)
        for i in range(0, len(zones), 3):
            gx, gy, gr = zones[i], zones[i + 1], zones[i + 2]
            if gr <= 0:
                continue
            mask |= (np.hypot(wx - gx, wy - gy) <= gr)
        return mask if mask.any() else None

    # ------------------------------------------------------------------
    def compute(self):
        now = time.monotonic()
        if now - self.last_compute < 0.15:
            return
        self.last_compute = now

        status = "WAITING_MAP_OR_LIDAR"
        detection = None
        mode = "N/A"
        centerline = None

        if self.map_msg is not None and self.cloud_mask is not None:
            if now - self.last_cloud > float(self.get_parameter("cloud_timeout_s").value):
                status = "LIDAR_STALE"
            else:
                try:
                    grid, pose = self.static_grid()
                    gmask = self.glass_mask()
                    # 玻璃：只有"已验证 + 新鲜"才允许当作打开，否则 fail-closed
                    out = self.algo.update(
                        grid, self.cloud_mask,
                        confirmed_lidar_obstacles=self.confirmed_mask,
                        stamp_s=now,
                        speed_mps=0.0,          # 如需更保守的动态余量，接 /ctrl_fb 速度
                        glass_region_mask=gmask,
                        glass_open_verified=self.manual_glass_verified,
                        glass_confidence=0.0,    # 本机没有可用的玻璃检测器 → 恒 0
                        glass_verifier_fresh=False,
                        start_x=0.0, start_y=0.0, start_yaw=0.0,  # 栅格原点就在车上
                    )
                    detection = out.detection
                    mode = out.mode
                    centerline = out.filtered_centerline
                    status = detection.status
                except Exception as exc:                            # noqa: BLE001
                    status = f"TF_OR_MAP_UNAVAILABLE: {exc}"

        active = bool(detection.active) if detection else False
        raw_width_for_vote = float(detection.width_m) if detection else 0.0

        # ---- 多轮投票：把逐帧抖动抹平，让占多数的状态定住 ----
        NO_VOTE = ("WAITING_MAP_OR_LIDAR", "LIDAR_STALE")
        transl = status.startswith("TF_OR_MAP_UNAVAILABLE")
        voted = False
        if status in NO_VOTE or transl:
            # 数据不可用：不投票，直接透传（保守，且清空历史避免污染）
            self._status_hist.clear()
            self._width_hist.clear()
        else:
            self._status_hist.append(status)
            self._width_hist.append((status, raw_width_for_vote))
            if len(self._status_hist) >= self.vote_min_frames:
                counts = collections.Counter(self._status_hist)
                # 并列时优先当前帧的状态（保证响应性）
                best = max(counts, key=lambda k: (counts[k], k == status))
                if best != status:
                    status = best
                    voted = True
                ws = [w for s, w in self._width_hist if s == status]
                if ws:
                    raw_width_for_vote = float(sorted(ws)[len(ws) // 2])
                active = status in ("PASSABLE", "BLOCKED", "UNCERTAIN",
                                    "GLASS_UNCERTAIN")

        # ---- 发布状态 ----
        self.status_pub.publish(String(data=status))
        self.active_pub.publish(Bool(data=active))
        self.mode_pub.publish(String(data=str(mode)))

        width = raw_width_for_vote if active else 0.0
        self.width_str_pub.publish(String(data=(f"{width:.3f} m" if active else "n/a")))

        # ---- 参考路径（base_link 系）----
        pts = centerline if centerline is not None else (
            detection.centerline if detection is not None else None)
        # 【投票期间的路径延续】当前帧可能没有检测结果（投票仍判 PASSABLE），
        # 这时若不发路径，窄门控制器会因路径超时（0.5s）而输出零速 ——
        # 表现就是"嘴上说有门、手上没有线 → 车不动"。
        # 所以记住最后一帧有效的中线，检测丢帧时继续沿用。
        if active and pts is not None and len(pts):
            self._last_active_pts = pts
        if active and pts is None:
            pts = self._last_active_pts
        if pts is not None and len(pts) >= 2:
            path = Path()
            path.header.stamp = self.get_clock().now().to_msg()
            path.header.frame_id = self.base
            for i, (x, y) in enumerate(pts):
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x = float(x)
                ps.pose.position.y = float(y)
                j = min(i + 1, len(pts) - 1)
                ang = math.atan2(float(pts[j][1]) - float(y), float(pts[j][0]) - float(x))
                ps.pose.orientation.z = math.sin(ang / 2.0)
                ps.pose.orientation.w = math.cos(ang / 2.0)
                path.poses.append(ps)
            self.path_pub.publish(path)

        # ---- 待行位判定：门在 active 且最近门沿已进入 staging_distance 内 ----
        staging = False
        if active and pts is not None and len(pts):
            nearest_x = min(float(p[0]) for p in pts)
            staging = nearest_x <= float(self.get_parameter("staging_distance_m").value)
        self.staging_pub.publish(Bool(data=bool(staging)))

        # ---- 出口净空：门已不 active（车已出门）且车尾无回波 ----
        exit_clear = bool((not active) and (self.rear_clear is True))
        self.exit_pub.publish(Bool(data=exit_clear))


def main(args=None):
    rclpy.init(args=args)
    node = NarrowPassageBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
