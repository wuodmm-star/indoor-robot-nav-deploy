"""捡垃圾：垃圾生成（仿真）+ 两路识别（车头 / 腕部，仿真）+ 夹爪替身（仿真）+ 总控。sim:=false 时只起总控（实车接自己的识别/夹爪）"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = {"use_sim_time": ParameterValue(LC("sim"), value_type=bool)}
    zone = [-6.0, 0.0, -2.8, -1.0]
    try:                                               # 仿真才要（垃圾生成器避开墙）；真车没装 fwmid_sim 包
        mp = os.path.join(get_package_share_directory("fwmid_sim"), "maps", "fw_20261014b.yaml")
    except Exception:  # noqa: BLE001
        mp = ""
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true"), DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("autostart", default_value="false"),
        DeclareLaunchArgument("look_only", default_value="false"),   # 10-17：只看不抓（不停车、不动臂）
        Node(package="fwmid_trash", executable="trash_spawner", name="trash_spawner", condition=IfCondition(LC("sim")),
             parameters=[{**sim, "zone": zone, "count": 6, "seed": ParameterValue(LC("seed"), value_type=int), "map_yaml": mp}]),
        Node(package="fwmid_trash", executable="sim_detector", name="front_det", condition=IfCondition(LC("sim")),
             # 远处小物体深度不稳 → 只认 2 m 内
             parameters=[{**sim, "camera": "/front_cam/front_cam", "max_range": 2.0, "min_area": 30}]),
        Node(package="fwmid_trash", executable="sim_detector", name="wrist_det", condition=IfCondition(LC("sim")),
             parameters=[{**sim, "camera": "/wrist_cam/wrist_cam", "max_range": 1.5, "min_area": 40, "seed": 5}]),
        Node(package="fwmid_trash", executable="grasp_attach", name="grasp_attach", condition=IfCondition(LC("sim")), parameters=[sim]),
        Node(package="fwmid_trash", executable="picker", name="trash_picker", output="screen",
             parameters=[{**sim, "zone": zone, "autostart": ParameterValue(LC("autostart"), value_type=bool),
                          "look_only": ParameterValue(LC("look_only"), value_type=bool)}]),
    ])
