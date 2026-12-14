"""FASTLIO2_ROS2 localizer + 适配节点（2026-10-28）。fw_mid.launch.py 默认带上（loc_shadow:=false 关）。
  mode:=shadow（默认）：和 hdl 并行，只发 /localizer_shadow/odom、对比写 ~/fw_runs/loc_shadow/*.csv，不碰 TF
  mode:=active        ：适配节点发 map→odom（要先关 hdl：fw_mid.launch.py localizer:=none 之类，否则 odom 两个父）
localizer 自己的 /tf（map→camera_init）重映射到 /localizer/tf，由适配节点换算；nice 10：CPU 紧时让 fast-lio / hdl 先跑。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("fwmid_loc_adapter"), "config", "localizer_fw.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("map_3d", default_value="/home/robot/maps/new_20261014b/site_3d.pcd"),
        DeclareLaunchArgument("mode", default_value="shadow"),
        Node(package="localizer", executable="localizer_node", name="localizer_node", namespace="localizer", output="screen",
             prefix="nice -n 10", parameters=[{"config_path": cfg}], remappings=[("/tf", "/localizer/tf")]),
        Node(package="fwmid_loc_adapter", executable="loc_adapter_node", name="loc_adapter", namespace="localizer_shadow", output="screen",
             parameters=[{"mode": LC("mode"), "map_pcd": LC("map_3d")}]),
    ])
