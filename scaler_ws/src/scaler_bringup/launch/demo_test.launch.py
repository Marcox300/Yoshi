"""Launch the Scaler Gazebo simulation and run the autonomous mission test.

Usage:
  ros2 launch scaler_bringup demo_test.launch.py
  ros2 launch scaler_bringup demo_test.launch.py world:=stairs_tube
  ros2 launch scaler_bringup demo_test.launch.py gui:=false rviz:=false
"""

from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    launch_dir = join(get_package_share_directory('scaler_bringup'), 'launch')

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(launch_dir, 'simulation.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'mode': 'sim',
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'tof_bias_left_mm': LaunchConfiguration('tof_bias_left_mm'),
            'tof_bias_right_mm': LaunchConfiguration('tof_bias_right_mm'),
            'tof_cal_left_mm': LaunchConfiguration('tof_cal_left_mm'),
            'tof_cal_right_mm': LaunchConfiguration('tof_cal_right_mm'),
            'tof_noise_left_stddev_mm': LaunchConfiguration('tof_noise_left_stddev_mm'),
            'tof_noise_right_stddev_mm': LaunchConfiguration('tof_noise_right_stddev_mm'),
            'tof_noise_seed': LaunchConfiguration('tof_noise_seed'),
        }.items(),
    )

    test_node = Node(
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
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='stairs',
            description='Gazebo world: stairs (no obstacle), stairs_tube, stairs_obstacle, empty'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('tof_bias_left_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_bias_right_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_cal_left_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_cal_right_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_left_stddev_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_right_stddev_mm', default_value='0.0'),
        DeclareLaunchArgument('tof_noise_seed', default_value='1'),
        DeclareLaunchArgument(
            'start_on_idle', default_value='true',
            description='Automatically press the virtual start button in IDLE'),
        DeclareLaunchArgument(
            'exit_when_done', default_value='true',
            description='Exit the test node on DONE or ERROR'),
        DeclareLaunchArgument(
            'telemetry_period', default_value='0.5',
            description='Seconds between IMU/ToF telemetry messages'),
        simulation,
        test_node,
    ])
