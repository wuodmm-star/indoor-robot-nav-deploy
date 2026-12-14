# FW-mid 导航：Nav2 的规划、控制、恢复、行为树四个服务 + 生命周期管理。
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("fw_mid_nav")
    params = os.path.join(pkg, "config", "nav2_params.yaml")
    bt = os.path.join(pkg, "config", "navigate_fw_mid.xml")
    bt_poses = os.path.join(pkg, "config", "navigate_through_poses_fw_mid.xml")  # 多点版（自带版要倒车，不能用）
    servers = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    cmd = LaunchConfiguration("nav_cmd_topic")
    return LaunchDescription([
        # 导航速度指令发到哪：默认 /cmd_vel（直接给底盘）。10-14 另一会话的窄门仲裁器要用时传 nav_cmd_topic:=/cmd_vel_nav2
        DeclareLaunchArgument("nav_cmd_topic", default_value="/cmd_vel"),
        # 窄门预判 + 预对正（2026-10-16）：true = 路线上有窄门时先在门前摆正再穿门；false = 只转发目标
        DeclareLaunchArgument("door_prealign", default_value="true"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server", output="screen",
             parameters=[params], remappings=[("cmd_vel", cmd)]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[params]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[params], remappings=[("cmd_vel", cmd)]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[params, {"default_nav_to_pose_bt_xml": bt, "default_nav_through_poses_bt_xml": bt_poses}]),
        # rviz 的 "2D Goal Pose" 发到 /goal_pose_raw，由它决定直接导航还是先在门前摆正（它不发速度指令）
        Node(package="door_prealign", executable="door_prealign_node", name="door_prealign", output="screen",
             parameters=[os.path.join(get_package_share_directory("door_prealign"), "config", "door_prealign.yaml"),
                         {"enabled": LaunchConfiguration("door_prealign")}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
             output="screen", parameters=[{"autostart": True, "node_names": servers, "bond_timeout": 10.0}]),
    ])
