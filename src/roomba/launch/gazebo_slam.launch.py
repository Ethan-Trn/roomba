"""Gazebo apartment + Roomba/LD06 + ros_gz_bridge + SLAM (+ optional RViz and auto-driving).

    ros2 launch roomba gazebo_slam.launch.py                # headless-friendly, auto-drives the route
    ros2 launch roomba gazebo_slam.launch.py rviz:=true drive:=false   # drive it yourself with teleop

NOT TESTED on the machine this was written on (Gazebo was not installed there). See docs/GAZEBO.md.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('roomba')
    gz_share = get_package_share_directory('ros_gz_sim')
    world = os.path.join(pkg, 'worlds', 'apartment.sdf')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true', description='false = headless (-s)'),
        # lets <uri>model://roomba_ld06</uri> resolve
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r {world}'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml')}], output='screen'),
        # the lidar sits on the robot's axis, so base_link -> lidar is a pure height offset
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.07', '--frame-id', 'base_link', '--child-frame-id', 'lidar']),
        Node(package='roomba', executable='slam', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='roomba', executable='route_driver', condition=IfCondition(LaunchConfiguration('drive')),
             parameters=[{'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'use_sim_time': True}]),
    ])
