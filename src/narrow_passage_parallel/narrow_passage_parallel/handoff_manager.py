"""Parallel command arbiter: Nav2 -> verified narrow control -> Nav2."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from .handoff_state import NarrowPassageHandoff


def safe_twist(msg, max_vx=0.18, max_vy=0.10, max_w=0.20):
    out = Twist()
    values = (msg.linear.x, msg.linear.y, msg.angular.z)
    if not all(math.isfinite(v) for v in values):
        return out
    out.linear.x = max(-max_vx, min(max_vx, msg.linear.x))
    out.linear.y = max(-max_vy, min(max_vy, msg.linear.y))
    out.angular.z = max(-max_w, min(max_w, msg.angular.z))
    return out


class HandoffManager(Node):
    def __init__(self):
        super().__init__('narrow_passage_handoff')
        self.declare_parameter('required_width_m', 0.80)
        self.declare_parameter('pass_frames', 3)
        self.declare_parameter('exit_frames', 3)
        # 接管期间容忍"短暂丢门"的帧数（真危险仍立刻停）—— 宽容模式：3 → 10
        self.declare_parameter('dropout_frames', 10)
        # BLOCKED_HOLD 停多久后自动重试（0 = 关闭，退回"必须人工 reset"）
        self.declare_parameter('blocked_retry_s', 2.0)
        self.declare_parameter('status_timeout_s', 0.50)
        self.declare_parameter('cmd_timeout_s', 0.30)
        self.declare_parameter('status_topic', '/narrow_passage/status')
        self.declare_parameter('active_topic', '/narrow_passage/active')
        self.declare_parameter('width_topic', '/narrow_passage/width')
        self.declare_parameter('staging_topic', '/narrow_passage/staging_reached')
        self.declare_parameter('exit_topic', '/narrow_passage/exit_clear')
        self.declare_parameter('reset_topic', '/narrow_passage/reset')
        self.declare_parameter('nav_cmd_topic', '/cmd_vel_nav2')
        self.declare_parameter('narrow_cmd_topic', '/cmd_vel_narrow')
        self.declare_parameter('output_cmd_topic', '/cmd_vel')
        self.declare_parameter('mode_topic', '/narrow_passage/control_mode')
        self.handoff = NarrowPassageHandoff(
            float(self.get_parameter('required_width_m').value),
            int(self.get_parameter('pass_frames').value),
            int(self.get_parameter('exit_frames').value),
            int(self.get_parameter('dropout_frames').value),
            float(self.get_parameter('blocked_retry_s').value),
        )
        self.status, self.active, self.width = 'WAITING_MAP_OR_LIDAR', False, 0.0
        self.staging_reached = self.exit_clear = self.reset_requested = False
        self.status_stamp = 0.0
        self.nav_cmd, self.nav_stamp = Twist(), 0.0
        self.narrow_cmd, self.narrow_stamp = Twist(), 0.0
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter('output_cmd_topic').value, 10)
        self.mode_pub = self.create_publisher(
            String, self.get_parameter('mode_topic').value, 10)
        self.create_subscription(String, self.get_parameter('status_topic').value,
                                 self.on_status, 10)
        self.create_subscription(Bool, self.get_parameter('active_topic').value,
                                 lambda m: setattr(self, 'active', m.data), 10)
        # The v2 detector publishes a formatted string; Float32 is accepted too.
        self.create_subscription(String, self.get_parameter('width_topic').value,
                                 self.on_width_text, 10)
        # NOTE: DDS 不允许同一话题名上存在两种类型。这里【绝不能】再对
        # /narrow_passage/width 订一个 Float32 —— 会抛
        # "create_subscription() called for existing topic name ... with
        #  incompatible type std_msgs::msg::dds_::Float32_" 并让节点启动失败。
        # （2026-10-14 因上传了旧副本，这行被带回来过，导致 handoff_manager 起不来）
        self.create_subscription(Bool, self.get_parameter('staging_topic').value,
                                 lambda m: setattr(self, 'staging_reached', m.data), 10)
        self.create_subscription(Bool, self.get_parameter('exit_topic').value,
                                 lambda m: setattr(self, 'exit_clear', m.data), 10)
        self.create_subscription(Bool, self.get_parameter('reset_topic').value,
                                 lambda m: setattr(self, 'reset_requested', m.data), 10)
        self.create_subscription(Twist, self.get_parameter('nav_cmd_topic').value,
                                 self.on_nav_cmd, 10)
        self.create_subscription(Twist, self.get_parameter('narrow_cmd_topic').value,
                                 self.on_narrow_cmd, 10)
        self.timer = self.create_timer(0.05, self.tick)
        self.get_logger().info('Parallel command handoff started; sole arbiter output is /cmd_vel')

    def now(self):
        return time.monotonic()

    def on_status(self, msg):
        self.status = msg.data
        self.status_stamp = self.now()

    def on_width_text(self, msg):
        try:
            self.width = float(msg.data.split()[0])
        except (ValueError, IndexError):
            self.width = 0.0

    def on_nav_cmd(self, msg):
        self.nav_cmd, self.nav_stamp = safe_twist(msg), self.now()

    def on_narrow_cmd(self, msg):
        self.narrow_cmd, self.narrow_stamp = safe_twist(msg), self.now()

    def tick(self):
        now = self.now()
        status = self.status
        if now - self.status_stamp > float(self.get_parameter('status_timeout_s').value):
            status = 'LIDAR_STALE'
        state = self.handoff.update(
            status=status, active=self.active, width_m=self.width,
            staging_reached=self.staging_reached, exit_clear=self.exit_clear,
            reset=self.reset_requested,
        )
        timeout = float(self.get_parameter('cmd_timeout_s').value)
        cmd = Twist()
        if self.handoff.command_source == 'nav2' and now - self.nav_stamp <= timeout:
            cmd = self.nav_cmd
        elif self.handoff.command_source == 'narrow' and now - self.narrow_stamp <= timeout:
            cmd = self.narrow_cmd
        self.cmd_pub.publish(cmd)
        self.mode_pub.publish(String(data=state))
        self.reset_requested = False


def main(args=None):
    rclpy.init(args=args)
    node = HandoffManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
