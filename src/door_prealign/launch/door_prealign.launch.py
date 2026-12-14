"""单独启动窄门预判节点（Nav2 已经在跑时用）。fw_mid_nav 的 navigation.launch.py 已经包含它，正常不用单独起。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("door_prealign"), "config", "door_prealign.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("enabled", default_value="true"),
        Node(package="door_prealign", executable="door_prealign_node", name="door_prealign", output="screen",
             parameters=[params, {"enabled": LaunchConfiguration("enabled")}]),
    ])
