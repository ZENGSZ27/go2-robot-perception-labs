#!/usr/bin/env python3
"""Go2 EDU state publisher, sensors and velocity interface for real or Gazebo use."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def real_nodes(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    lidar_params = LaunchConfiguration('lidar_params_file').perform(context)
    model = Path(get_package_share_directory('go2_edu_description')) / 'urdf/go2_description.urdf'
    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': ParameterValue(model.read_text(), value_type=str),
            }],
            output='screen',
        ),
        Node(
            package='go2w_driver',
            executable='real_slam_bridge',
            name='go2w_real_slam_bridge',
            parameters=([lidar_params] if lidar_params else []) + [{
                'use_sim_time': use_sim_time,
                'robot_model': 'go2_edu',
            }],
            output='screen',
        ),
        Node(
            package='go2w_driver',
            executable='cmd_vel_bridge',
            name='go2w_cmd_vel_bridge',
            parameters=[{
                'use_sim_time': use_sim_time,
                'sim_mode': False,
                'sdk_interface': ParameterValue(LaunchConfiguration('sdk_interface'), value_type=str),
                'max_vx': ParameterValue(LaunchConfiguration('max_vx'), value_type=float),
                'disable_onboard_obstacle_avoidance': False,
            }],
            condition=IfCondition(LaunchConfiguration('enable_motion')),
            output='screen',
        ),
    ]


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    sim_mode = LaunchConfiguration('sim_mode')
    driver_dir = Path(get_package_share_directory('go2w_driver'))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('sim_mode', default_value='false'),
        DeclareLaunchArgument('lidar_params_file', default_value=str(driver_dir / 'config/go2_edu_lidar.yaml')),
        DeclareLaunchArgument('sdk_interface', default_value=''),
        DeclareLaunchArgument('max_vx', default_value='0.25'),
        DeclareLaunchArgument('enable_motion', default_value='true'),
        OpaqueFunction(function=real_nodes, condition=UnlessCondition(sim_mode)),
        # Gazebo owns /odom and odom -> base_footprint -> base TF.
        Node(
            package='go2w_perception',
            executable='cloud_to_scan_node',
            name='go2w_cloud_to_scan',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(sim_mode),
        ),
    ])
