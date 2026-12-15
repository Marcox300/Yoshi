"""Publish the Scaler robot description (robot_state_publisher).

Standalone it shows the model in RViz with joint sliders (and static identity odom -> base_link).
Simulation and Digital Twin launch files include it with jsp_gui:=false, static_odom:=false,
rviz:=false and hardware:=gazebo.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('scaler_description')

    hardware = LaunchConfiguration('hardware')
    use_sim_time = LaunchConfiguration('use_sim_time')

    robot_description = ParameterValue(
        Command([
            'xacro ', PathJoinSubstitution([pkg, 'robots', 'scaler.urdf.xacro']),
            ' hardware:=', hardware,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='mock',
                              description='ros2_control hardware plugin: mock | gazebo'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('jsp_gui', default_value='true',
                              description='Start joint_state_publisher_gui (standalone model check)'),
        DeclareLaunchArgument('static_odom', default_value='true',
                              description='Publish static identity odom -> base_link for standalone RViz'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                'publish_frequency': 100.0,
            }],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('static_odom')),
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'odom', '--child-frame-id', 'base_link'],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('jsp_gui')),
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('rviz')),
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'scaler.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
