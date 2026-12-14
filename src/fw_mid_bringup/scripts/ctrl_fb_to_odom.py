#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ctrl_fb -> /odom（+ 可选 TF odom -> base_link）

单位：ctrl_fb_x_linear m/s；ctrl_fb_z_angular deg/s -> rad/s。
比例校正：linear_scale / angular_scale（launch 里给 0.963 / 1.0，2026-10-10 录像对照 FAST-LIO 拟合）。
TF 职责唯一：odom -> base_link 由 FAST-LIO 链路发，launch 里 publish_tf 必须为 false（true 只用于不开 FAST-LIO 的时候）。
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from yhs_can_msgs.msg import CtrlFb


class CtrlFbToOdom(Node):
    def __init__(self):
        super().__init__("ctrl_fb_to_odom")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        self.publish_tf = bool(self.declare_parameter("publish_tf", True).value)
        self.linear_scale = float(self.declare_parameter("linear_scale", 1.0).value)
        self.angular_scale = float(self.declare_parameter("angular_scale", 1.0).value)
        self.x = self.y = self.th = 0.0
        self.last_time = None
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.br = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(CtrlFb, "/ctrl_fb", self.on_fb, 10)
        self.get_logger().info("ctrl_fb_to_odom 已启动 (publish_tf=%s, linear_scale=%.3f, angular_scale=%.3f)"
                               % (self.publish_tf, self.linear_scale, self.angular_scale))

    def on_fb(self, msg):
        now = self.get_clock().now()
        vx = self.linear_scale * float(msg.ctrl_fb_x_linear)                  # m/s
        wz = self.angular_scale * math.radians(float(msg.ctrl_fb_z_angular))  # deg/s -> rad/s
        if self.last_time is not None:
            dt = (now - self.last_time).nanoseconds * 1e-9
            if 0.0 < dt < 1.0:
                self.x += vx * math.cos(self.th) * dt
                self.y += vx * math.sin(self.th) * dt
                self.th += wz * dt
        self.last_time = now
        qz, qw = math.sin(self.th / 2.0), math.cos(self.th / 2.0)
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.pose.covariance[0] = odom.pose.covariance[7] = 0.05
        odom.pose.covariance[14] = odom.pose.covariance[21] = odom.pose.covariance[28] = 1e6
        odom.pose.covariance[35] = 0.1
        odom.twist.covariance[0] = odom.twist.covariance[7] = 0.01
        odom.twist.covariance[14] = odom.twist.covariance[21] = odom.twist.covariance[28] = 1e6
        odom.twist.covariance[35] = 0.05
        self.pub.publish(odom)
        if self.br is not None:
            t = TransformStamped()
            t.header.stamp = odom.header.stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.br.sendTransform(t)


def main():
    rclpy.init()
    node = CtrlFbToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
