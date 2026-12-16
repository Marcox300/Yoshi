"""Scaler Gazebo Harmonic simulation & Digital Twin launch (standalone environment).

Launch this in Terminal 1, then run EITHER the test OR the real ESP32 in Terminal 2:
  - Terminal 2 (test):  ros2 launch scaler_bringup demo_test.launch.py
                        (or: ros2 run scaler_twin scaler_test_jump / scaler_cli)
  - Terminal 2 (ESP32): ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

Modes:
  mode:=auto  (default) Accepts test/CLI commands in simulation AND automatically switches
              to live Digital Twin mirror mode whenever an external ESP32 publishes /scaler/*
  mode:=sim   Pure physics simulation + virtual firmware publishing /scaler/*
  mode:=twin  Dedicated Digital Twin mirror-only node (never publishes /scaler/*)
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
        condition=IfCondition(PythonExpression(["'", mode, "' in ('auto', 'sim')"])),
        package='scaler_twin',
        executable='scaler_sim_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'auto_start_mission': ParameterValue(auto_start, value_type=bool),
            'auto_esp32_mirror': ParameterValue(
                PythonExpression(["'", mode, "' == 'auto'"]), value_type=bool),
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
        DeclareLaunchArgument(
            'mode', default_value='auto',
            description='auto (sim + auto-mirror ESP32) | sim (virtual firmware) | twin (mirror only)'),
        DeclareLaunchArgument('auto_start', default_value='false',
                              description='Start autonomous stair mission immediately without button press'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        gazebo,
        controllers,
        sim_node,
        twin_mirror_node,
    ])
