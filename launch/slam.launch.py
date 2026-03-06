#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg      = get_package_share_directory('my_robot')
    pkg_slam = get_package_share_directory('slam_toolbox')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': os.path.join(pkg, 'config', 'slam.yaml'),
            'use_sim_time': use_sim_time}.items())

    # RViz: visualisation tool. Shows robot, map, sensor data in 3D
    rviz = Node(
        package='rviz2', executable='rviz2',
        parameters=[{'use_sim_time': use_sim_time}], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        slam, rviz])
