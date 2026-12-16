"""Standalone demo test launch (to run in parallel with simulation.launch.py).

Does NOT launch Gazebo. Start the simulation first in another terminal:
  Terminal 1: ros2 launch scaler_bringup simulation.launch.py
  Terminal 2: ros2 launch scaler_bringup demo_test.launch.py

Walks forward for 2 seconds, stops/parks, jumps, and prints live IMU & ToF readings.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'forward_speed', default_value='0.08',
            description='Forward linear.x velocity (m/s) sent on /cmd_vel'),
        DeclareLaunchArgument(
            'walk_duration', default_value='2.0',
            description='Duration (s) of forward walking before stopping to jump'),
        DeclareLaunchArgument(
            'exit_when_done', default_value='true',
            description='Whether scaler_test_jump exits after completing the jump'),
        DeclareLaunchArgument(
            'standalone_fallback', default_value='false',
            description='If true, generate synthetic IMU/ToF if Gazebo is not running'),

        Node(
            package='scaler_twin',
            executable='scaler_test_jump',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'forward_speed': ParameterValue(
                    LaunchConfiguration('forward_speed'), value_type=float),
                'walk_duration': ParameterValue(
                    LaunchConfiguration('walk_duration'), value_type=float),
                'exit_when_done': ParameterValue(
                    LaunchConfiguration('exit_when_done'), value_type=bool),
                'standalone_fallback': ParameterValue(
                    LaunchConfiguration('standalone_fallback'), value_type=bool),
            }],
        ),
    ])
