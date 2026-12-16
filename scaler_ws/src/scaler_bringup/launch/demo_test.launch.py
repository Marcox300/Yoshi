"""Run the autonomous Mission test alongside simulation.launch.py.

Terminal 1: ros2 launch scaler_bringup simulation.launch.py
Terminal 2: ros2 launch scaler_bringup demo_test.launch.py

The test node waits for INIT -> IDLE, presses the virtual button once and
monitors the Mission until DONE or ERROR. It never publishes /cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'start_on_idle', default_value='true',
            description='Automatically press the virtual start button in IDLE'),
        DeclareLaunchArgument(
            'exit_when_done', default_value='true',
            description='Exit the test node on DONE or ERROR'),
        DeclareLaunchArgument(
            'telemetry_period', default_value='0.5',
            description='Seconds between IMU/ToF telemetry messages'),
        Node(
            package='scaler_twin',
            executable='scaler_test_jump',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'start_on_idle': ParameterValue(
                    LaunchConfiguration('start_on_idle'), value_type=bool),
                'exit_when_done': ParameterValue(
                    LaunchConfiguration('exit_when_done'), value_type=bool),
                'telemetry_period': ParameterValue(
                    LaunchConfiguration('telemetry_period'), value_type=float),
            }],
        ),
    ])
