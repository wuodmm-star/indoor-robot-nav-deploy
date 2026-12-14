#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 rviz2 里画出车体（底盘方框 + 朝向箭头，不发 TF）"""
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker


class RobotMarker(Node):
    def __init__(self):
        super().__init__("robot_marker")
        self.frame_id = self.declare_parameter("frame_id", "base_link").value
        self.length = float(self.declare_parameter("length", 0.70).value)
        self.width = float(self.declare_parameter("width", 0.60).value)
        self.height = float(self.declare_parameter("height", 0.30).value)
        rate = float(self.declare_parameter("rate", 10.0).value)
        topic = self.declare_parameter("topic", "/visualization_marker").value
        self.pub = self.create_publisher(Marker, topic, QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info("车体 Marker 已启动: frame=%s %.2fx%.2fx%.2f m" % (self.frame_id, self.length, self.width, self.height))

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        box = Marker()
        box.header.frame_id = self.frame_id
        box.header.stamp = stamp
        box.ns, box.id, box.type, box.action = "robot", 0, Marker.CUBE, Marker.ADD
        box.pose.position.z = self.height / 2.0
        box.pose.orientation.w = 1.0
        box.scale.x, box.scale.y, box.scale.z = self.length, self.width, self.height
        box.color.r, box.color.g, box.color.b, box.color.a = 0.2, 0.6, 1.0, 0.85
        self.pub.publish(box)
        arrow = Marker()
        arrow.header.frame_id = self.frame_id
        arrow.header.stamp = stamp
        arrow.ns, arrow.id, arrow.type, arrow.action = "robot", 1, Marker.ARROW, Marker.ADD
        arrow.pose.orientation.w = 1.0
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.06, 0.12, 0.12
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 1.0, 0.0, 1.0
        arrow.points = [Point(x=-self.length / 2.0, y=0.0, z=0.02), Point(x=self.length / 2.0, y=0.0, z=0.02)]
        self.pub.publish(arrow)


def main():
    rclpy.init()
    node = RobotMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
