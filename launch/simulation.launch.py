#!/usr/bin/env python3

import os, xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('my_robot')

    robot_desc = xacro.process_file(
        os.path.join(pkg, 'description', 'robot.urdf.xacro')).toxml()

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world_file   = os.path.join(pkg, 'worlds', 'race_track.sdf')

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc,
                     'use_sim_time': use_sim_time}])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 2 ', world_file],  # -r = run immediately, -v 2 = verbose
            'on_exit_shutdown': 'true'}.items())

    spawn = TimerAction(period=3.0, actions=[
        Node(package='ros_gz_sim', executable='create',
             arguments=['-name', 'my_robot',
                        '-topic', '/robot_description',
                        '-x', '-12.0', '-y', '14.0', '-z', '0.08'],
             output='screen')])

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        parameters=[{'config_file': os.path.join(pkg, 'config', 'gz_bridge.yaml')}],
        output='screen')

    diff_drive = TimerAction(period=5.0, actions=[
        Node(
            package='my_robot',
            executable='differential_drive_odometry',
            name='differential_drive_odometry',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'wheel_radius': 0.06,
                'wheel_separation': 0.31,
                'encoder_noise_stddev': 0.001,
            }]
        )
    ])


    ekf = TimerAction(period=10.0, actions=[
        Node(package='robot_localization',
             executable='ekf_node',
             name='ekf_filter_node',
             output='screen',
             parameters=[os.path.join(pkg, 'config', 'ekf.yaml'),
                         {'use_sim_time': use_sim_time}])])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        rsp, gazebo, spawn, bridge, diff_drive, ekf,
    ])
