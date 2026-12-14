# FW-mid 建图：底盘 + 雷达 + FAST-LIO（打开存图）+ slam_toolbox 建 2D 图 + rviz + 录原始数据包。车由人开（遥控器）。
#   ros2 launch fw_mid_nav mapping.launch.py out_dir:=/home/robot/maps/new_20261013
# 走完一圈后（程序不要先关）：
#   ros2 service call /map_save std_srvs/srv/Trigger                         # 3D：FAST-LIO 写出 <out_dir>/site_3d_camera_init.pcd
#   ros2 run nav2_map_server map_saver_cli -f <out_dir>/site                  # 2D：site.pgm + site.yaml
# 3D 图是 FAST-LIO 的 camera_init 坐标系，要平移到地图坐标系（odom→camera_init 静态变换 0.28, 0, 0.355）：
#   pcl_transform_point_cloud <out_dir>/site_3d_camera_init.pcd <out_dir>/site_3d.pcd -trans 0.28,0,0.355
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _make_out_dir(context):
    os.makedirs(os.path.join(LaunchConfiguration("out_dir").perform(context), "bag_parent"), exist_ok=True)
    return []


def generate_launch_description():
    arg = LaunchConfiguration
    pkg = get_package_share_directory("fw_mid_nav")
    out = arg("out_dir")
    return LaunchDescription([
        DeclareLaunchArgument("out_dir", default_value="/home/robot/maps/new"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("record_bag", default_value="true"),   # 原始雷达+IMU+底盘反馈，约 26 MB/s，留着可离线重建图
        OpaqueFunction(function=_make_out_dir),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "bringup.launch.py")),
                                 launch_arguments={"save_map": "true",
                                                   "map_save_path": [out, "/site_3d_camera_init.pcd"]}.items()),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", output="screen",
             parameters=[os.path.join(pkg, "config", "slam_toolbox_mapping.yaml")]),
        Node(package="rviz2", executable="rviz2", name="rviz2", condition=IfCondition(arg("rviz")),
             arguments=["-d", os.path.join(pkg, "rviz", "nav.rviz")]),
        ExecuteProcess(condition=IfCondition(arg("record_bag")),
                       cmd=["ros2", "bag", "record", "-o", [out, "/bag_parent/raw"],
                            "--qos-profile-overrides-path", os.path.join(pkg, "config", "bag_qos_best_effort.yaml"),
                            "/rslidar_points_init", "/rslidar_imu_init", "/ctrl_fb", "/tf_static"],
                       output="screen"),
    ])
