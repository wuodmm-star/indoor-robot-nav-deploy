#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cmd_vel -> ctrl_cmd（速度指令 -> 底盘 CAN 指令）

单位约定：/cmd_vel.angular.z rad/s -> /ctrl_cmd.ctrl_cmd_z_angular deg/s（本节点负责换算）
底盘从静止到动起来有 0.5 s 以上的延迟：非零指令至少保持 hold 秒；超过 hold 秒没有新指令自动发零速（看门狗）。

全向（横移）模式（2026-10-14 加）
--------------------------------
现场要求：到达待行位后，用全向模式把姿态【横向】调到门中线，而不是靠转向一点点掰。
  * 4T4D（gear 6）不允许横移；横移必须用 crab 档（gear 8）。
  * enable_lateral 默认 false —— 不打开时行为与原来【完全一致】（y 丢弃、档位固定）。
  * crab_requires_still 默认 true —— 只在"没有前进/转向分量"时才切 crab 档，
    避免行进中换挡（底盘对换挡的行为未知，保守处理）。

2026-10-29 与 C++ 版同步：spin_snap_x（默认 0.01）——|x|、|y| < spin_snap_x 且 z ≠ 0 时 x = 0（固件只认 x == 0 为原地转，
毫米级 x 会让它在原地转姿态和行驶几何之间来回打轮）；spin_min_wz 原地转死区（默认 0 = 关）。详见 C++ 版文件头。
"""
import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from yhs_can_msgs.msg import CtrlCmd


class CmdVelToCtrlCmd(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_ctrl_cmd")
        self.gear = int(self.declare_parameter("gear", 6).value)
        # ---- 全向（横移）模式 ----
        self.enable_lateral = bool(self.declare_parameter("enable_lateral", False).value)
        self.crab_gear = int(self.declare_parameter("crab_gear", 8).value)
        self.crab_threshold = float(self.declare_parameter("crab_threshold", 0.01).value)
        self.crab_requires_still = bool(
            self.declare_parameter("crab_requires_still", True).value)
        self.min_active = float(self.declare_parameter("minimum_active_duration", 0.8).value)
        self.timeout = float(self.declare_parameter("cmd_timeout", 0.8).value)
        rate = float(self.declare_parameter("publish_rate", 20.0).value)
        self.spin_min_wz = float(self.declare_parameter("spin_min_wz", 0.0).value)
        self.spin_x_eps = float(self.declare_parameter("spin_x_eps", 0.01).value)
        self.spin_snap_x = float(self.declare_parameter("spin_snap_x", 0.01).value)
        # 保持时间取两者较大值，保证"至少保持 0.8s"和"0.8s 看门狗"同时成立
        self.hold = max(self.min_active, self.timeout)
        self.last_cmd = None          # (x, y, z)，最近一次非零指令
        self.last_time = None
        self.lock = threading.Lock()  # 定时器和速度回调共用数据，加锁（换成多线程执行器也安全）
        self.pub = self.create_publisher(CtrlCmd, "/ctrl_cmd", 5)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 5)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            "cmd_vel_to_ctrl_cmd 已启动: gear=%d hold=%.2fs 横移=%s(crab gear %d)"
            % (self.gear, self.hold, "开" if self.enable_lateral else "关", self.crab_gear))

    def on_cmd_vel(self, msg):
        x = float(msg.linear.x)
        y = float(msg.linear.y)
        z = float(msg.angular.z)
        with self.lock:
            if abs(x) < 1e-4 and abs(y) < 1e-4 and abs(z) < 1e-4:
                self.last_cmd = None          # 明确的"停车"指令：立即归零
            else:
                self.last_cmd = (x, y, z)
                self.last_time = self.get_clock().now()
                return
        self.publish(0.0, 0.0, 0.0)

    def on_timer(self):
        with self.lock:
            cmd = self.last_cmd
            if cmd is not None and (self.get_clock().now() - self.last_time).nanoseconds * 1e-9 > self.hold:
                self.last_cmd = cmd = None    # 看门狗：指令太旧，停车
        if cmd is None:
            self.publish(0.0, 0.0, 0.0)
        else:
            self.publish(cmd[0], cmd[1], cmd[2])

    def publish(self, x, y, z):
        if self.spin_snap_x > 0 and abs(x) < self.spin_snap_x and abs(y) < self.spin_snap_x and abs(z) > 1e-4:
            x = 0.0                                       # 转弯时的毫米级 x：置零，固件保持原地转姿态
        if self.spin_min_wz > 0 and abs(x) < self.spin_x_eps and abs(y) < self.spin_x_eps and 0 < abs(z) < self.spin_min_wz:
            z = 0.0
        # 档位选择：需要原地横移时用 crab 档（gear 8），否则用原来的 4T4D 档（gear 6）
        gear = self.gear
        vy = 0.0
        if self.enable_lateral and abs(y) > self.crab_threshold:
            still = abs(x) < 1e-4 and abs(z) < 1e-4
            if still or not self.crab_requires_still:
                gear = self.crab_gear
                vy = float(y)
        msg = CtrlCmd()
        msg.ctrl_cmd_gear = gear
        msg.ctrl_cmd_x_linear = float(x)
        msg.ctrl_cmd_y_linear = vy                         # 全向模式下的横移速度
        msg.ctrl_cmd_z_angular = float(math.degrees(z))    # rad/s -> deg/s
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CmdVelToCtrlCmd()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.publish(0.0, 0.0, 0.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
