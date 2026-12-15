"""Spawn the ros2_control controllers (controller_manager runs inside gz_ros2_control)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def spawner(controller):
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[controller, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )


def generate_launch_description():
    return LaunchDescription([
        spawner('joint_state_broadcaster'),
        spawner('mechanism_position_controller'),
        spawner('carriage_effort_controller'),
    ])
