"""Launch Scaler in Live Digital Twin mirror mode (connects directly to real ESP32 /scaler/* topics)."""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = join(get_package_share_directory('scaler_bringup'), 'launch')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='stairs',
                              description='stairs | stairs_obstacle | empty'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(join(launch_dir, 'simulation.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'mode': 'twin',
                'gui': LaunchConfiguration('gui'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
    ])
