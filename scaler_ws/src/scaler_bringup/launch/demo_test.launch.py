"""All-in-one demo launch: Gazebo Harmonic + controllers + scaler_sim_node + scaler_test_jump.

Walks forward for 2 seconds, stops/parks, jumps, and prints live simulated IMU & ToF readings.
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = join(get_package_share_directory('scaler_bringup'), 'launch')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty',
                              description='empty | stairs | stairs_obstacle'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('exit_when_done', default_value='false',
                              description='Whether scaler_test_jump exits after completing the jump'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(join(launch_dir, 'simulation.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'mode': 'sim',
                'auto_start': 'false',
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),

        Node(
            package='scaler_twin',
            executable='scaler_test_jump',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'exit_when_done': LaunchConfiguration('exit_when_done'),
            }],
        ),
    ])
