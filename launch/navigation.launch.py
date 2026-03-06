#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg      = get_package_share_directory('my_robot')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_yaml     = LaunchConfiguration('map',
        default=os.path.join(pkg, 'maps', 'map.yaml'))
    params       = os.path.join(pkg, 'config', 'nav2_params.yaml')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'localization_launch.py')),
        launch_arguments={'map': map_yaml, 'use_sim_time': use_sim_time,
                          'params_file': params, 'autostart': 'true'}.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': use_sim_time,
                          'params_file': params, 'autostart': 'true'}.items())

    # Delay RViz 5s — Nav2 needs to fully start before RViz connects
    rviz = TimerAction(period=5.0, actions=[
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(pkg_nav2, 'rviz', 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': use_sim_time}], output='screen')])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg,'maps','map.yaml')),
        localization, navigation, rviz])
