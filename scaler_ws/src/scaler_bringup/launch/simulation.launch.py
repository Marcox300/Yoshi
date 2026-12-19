"""Scaler Gazebo Harmonic simulation & Digital Twin launch (standalone environment).

Launch this in Terminal 1, then run the mission test in Terminal 2:
  - Terminal 2: ros2 launch scaler_bringup demo_test.launch.py

Modes:
  mode:=sim   Standalone physics simulation + virtual firmware publishing /scaler/* (default)
  mode:=auto  Optional live Digital Twin mirror mode
  mode:=twin  Dedicated Digital Twin mirror-only node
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
            'auto_esp32_mirror': ParameterValue(
                PythonExpression(["'", mode, "' == 'auto'"]), value_type=bool),
            'tof_bias_left_mm': ParameterValue(
                LaunchConfiguration('tof_bias_left_mm'), value_type=float),
            'tof_bias_right_mm': ParameterValue(
                LaunchConfiguration('tof_bias_right_mm'), value_type=float),
            'tof_cal_left_mm': ParameterValue(
                LaunchConfiguration('tof_cal_left_mm'), value_type=float),
            'tof_cal_right_mm': ParameterValue(
                LaunchConfiguration('tof_cal_right_mm'), value_type=float),
            'tof_noise_left_stddev_mm': ParameterValue(
                LaunchConfiguration('tof_noise_left_stddev_mm'), value_type=float),
            'tof_noise_right_stddev_mm': ParameterValue(
                LaunchConfiguration('tof_noise_right_stddev_mm'), value_type=float),
            'tof_noise_seed': ParameterValue(
                LaunchConfiguration('tof_noise_seed'), value_type=int),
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
            'mode', default_value='sim',
            description='sim (standalone physics simulation) | auto (optional ESP32 mirror) | twin (mirror only)'),
        DeclareLaunchArgument('tof_bias_left_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_bias_right_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_cal_left_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_cal_right_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_left_stddev_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_right_stddev_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_seed', default_value='1'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        gazebo,
        controllers,
        sim_node,
        twin_mirror_node,
    ])
