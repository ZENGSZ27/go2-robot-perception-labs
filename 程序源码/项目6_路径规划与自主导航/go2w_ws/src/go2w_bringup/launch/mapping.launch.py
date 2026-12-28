#!/usr/bin/env python3
"""2D SLAM mapping launch using slam_toolbox (real robot or Gazebo sim)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('go2w_bringup')
    nav_dir = get_package_share_directory('go2w_navigation')
    slam_dir = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_mode = LaunchConfiguration('sim_mode')
    use_rviz = LaunchConfiguration('use_rviz')
    slam_params = LaunchConfiguration('slam_params_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('sim_mode', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('lidar_params_file', default_value=os.path.join(
            get_package_share_directory('go2w_driver'), 'config', 'go2_edu_lidar.yaml')),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(nav_dir, 'config', 'slam_params.yaml'),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'robot.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'sim_mode': sim_mode,
                'lidar_params_file': LaunchConfiguration('lidar_params_file'),
                'enable_motion': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_dir, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'slam_params_file': slam_params,
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(bringup_dir, 'rviz', 'go2w_navigation.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(use_rviz),
        ),
    ])
