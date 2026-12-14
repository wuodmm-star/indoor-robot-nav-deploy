"""只启动窄门【检测】节点（只读，不发 cmd_vel）。

刻意不启动 handoff_manager / narrow_controller：仲裁器一旦成为 /cmd_vel 的唯一
发布者，而门被判 BLOCKED，就会以 20Hz 永久输出零速把整车自主导航冻结。接管必须
在门能被判 PASSABLE、且横移问题解决之后，由人显式启动。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('narrow_passage_parallel'),
        'config', 'narrow_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='narrow_passage_parallel',
            executable='bridge',
            name='narrow_passage_bridge',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
