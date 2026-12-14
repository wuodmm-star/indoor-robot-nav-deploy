from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    manager = Node(
        package='narrow_passage_parallel', executable='handoff_manager',
        name='narrow_passage_handoff', output='screen',
    )
    controller = Node(
        package='narrow_passage_parallel', executable='narrow_controller',
        name='narrow_passage_controller', output='screen',
    )
    return LaunchDescription([manager, controller])
