"""Full Scaler Gazebo simulation & Digital Twin launch.

Modes:
  mode:=sim   (default) Physics simulation + simulated firmware publishing /scaler/*
  mode:=twin  Live Digital Twin mirroring a real micro-ROS ESP32 publishing /scaler/*
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    launch_dir = join(get_package_share_directory('scaler_bringup'), 'launch')

    mode = LaunchConfiguration('mode')
    auto_start = LaunchConfiguration('auto_start')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(launch_dir, 'robot_gazebo.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world'),
                          'gui': LaunchConfiguration('gui'),
                          'rviz': LaunchConfiguration('rviz')}.items(),
    )

    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(launch_dir, 'robot_controllers.launch.py')),
    )

    sim_node = Node(
        condition=IfCondition(PythonExpression(["'", mode, "' == 'sim'"])),
        package='scaler_twin',
        executable='scaler_sim_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'auto_start_mission': auto_start,
        }],
    )

    twin_mirror_node = Node(
        condition=IfCondition(PythonExpression(["'", mode, "' == 'twin'"])),
        package='scaler_twin',
        executable='scaler_twin_mirror',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'use_imu_orientation': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='stairs',
                              description='stairs | stairs_obstacle | empty'),
        DeclareLaunchArgument('mode', default_value='sim',
                              description='sim (virtual firmware + physics) | twin (mirror real ESP32 /scaler/*)'),
        DeclareLaunchArgument('auto_start', default_value='false',
                              description='Start autonomous stair mission immediately without button press'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        gazebo,
        controllers,
        sim_node,
        twin_mirror_node,
    ])
