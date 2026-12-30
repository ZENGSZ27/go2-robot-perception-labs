#!/usr/bin/env python3
"""Nav2 + AMCL + Docking + Safety launch for Unitree Go2 EDU competition."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from go2w_bringup.course import load_course


# 通过入口脚本传入地图绝对路径，用同一份参数启动定位、规划和控制。
def generate_launch_description():
    nav_dir = get_package_share_directory('go2w_navigation')
    return LaunchDescription([
        # 有线连接的实机默认使用系统时钟，不等待仿真时间。
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 地图文件由 launch_go2_nav_rviz.sh 选定，必须对应本次实验环境。
        DeclareLaunchArgument('map', description='Absolute path to the saved occupancy map YAML'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(nav_dir, 'config', 'nav2_params.yaml')),
        # 导航参数描述算法行为，航点文件另行提供初始点、场地与停靠参数。
        DeclareLaunchArgument('waypoints_file', default_value=os.path.join(nav_dir, 'config', 'waypoints.yaml')),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('geofence_enabled', default_value='true'),
        DeclareLaunchArgument('field_mode', default_value='false'),
        OpaqueFunction(function=launch_nodes),
    ])


# 启动参数在这里展开，便于根据当前模式选择需要加载的配置。
def launch_nodes(context):
    bringup_dir = get_package_share_directory('go2w_bringup')
    nav_dir = get_package_share_directory('go2w_navigation')
    loc_dir = get_package_share_directory('go2w_localization')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    waypoints_file = LaunchConfiguration('waypoints_file')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    use_ekf = LaunchConfiguration('use_ekf')
    geofence_enabled = LaunchConfiguration('geofence_enabled')

    field_mode = LaunchConfiguration('field_mode').perform(context).lower() == 'true'
    # P0_home 给出启动参考位置，运行时还应在 RViz 核对实际位置和朝向。
    course = load_course(waypoints_file.perform(context))
    initial = course['waypoints']['P0_home']
    arena = course['arena']
    docking = course['docking']

    # 把启动时确定的时钟与地图文件写入本次进程使用的临时参数。
    # RewrittenYaml 不会覆盖原来的导航配置文件。
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml,
    }
    # 只有场地模式才从车体半尺寸重建矩形轮廓，常规模式读取原参数。
    if field_mode:
        x, y = float(arena['chassis_half_x']), float(arena['chassis_half_y'])
        param_substitutions['footprint'] = str([[x, y], [x, -y], [-x, -y], [-x, y]])
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites=param_substitutions,
        convert_types=True,
    )
    nav_params = [configured_params]
    if field_mode:
        nav_params.append(os.path.join(nav_dir, 'config', 'field_nav2_overrides.yaml'))

    # 各节点使用一致的 TF 话题名，保证地图、里程计和机身坐标能互相转换。
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # 定位和导航分别交由两个生命周期管理器配置、激活和关闭。
    # 定位就绪只表明地图与 AMCL 可用，还需检查导航组的状态。
    loc_nodes = ['map_server', 'amcl']
    nav_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    return [
        # Optional EKF fusion (disabled by default to prevent duplicate odom->base_footprint TF)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(loc_dir, 'config', 'ekf.yaml'), {'use_sim_time': use_sim_time}],
            condition=IfCondition(use_ekf),
        ),

        # Localization lifecycle servers
        # 地图服务根据 YAML 的路径、分辨率和原点载入 PGM，发布 /map。
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps,
        ),
        # AMCL 利用激光与地图的匹配结果估计位姿，并提供 map 到 odom 的变换。
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[configured_params, {
                'initial_pose.x': float(initial['x']), 'initial_pose.y': float(initial['y']),
                'initial_pose.yaw': float(initial['yaw']),
            }],
            remappings=tf_remaps,
        ),
        # 定位组只管理 map_server 和 amcl，不重复管理规划与控制节点。
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': loc_nodes,
            }],
        ),

        # Navigation lifecycle servers (velocity_smoother routes into safety_monitor via /cmd_vel_smoothed)
        # 局部控制器跟踪全局路径，输出速度先送入 cmd_vel_nav。
        # 此处的重映射让速度经过后续平滑和安全检查。
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=nav_params,
            remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
        ),
        # 路径平滑器处理离散路径点，速度平滑器负责另一层的速度变化限制。
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps,
        ),
        # 规划器读取全局代价地图，根据当前位置和目标位置搜索可通行路径。
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=nav_params,
            remappings=tf_remaps,
        ),
        # 恢复行为也会产生速度请求，因而与路径控制器使用同一条速度处理链。
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
        ),
        # 行为树协调路径规划、路径跟踪和失败恢复，对外提供导航动作服务。
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps,
        ),
        # 航点跟随器依次处理多个目标，单点导航时也保留该服务。
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_params],
            remappings=tf_remaps,
        ),
        # 平滑器按设定的频率更新目标速度，输出交由安全监控节点处理。
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=nav_params,
            remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')],
        ),
        # 导航组的成员顺序由 nav_nodes 定义，每个节点只由本组管理。
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': nav_nodes,
            }],
        ),

        # AMCL initial pose & convergence monitor
        # 初始位姿发布器和 AMCL 从同一组参数读取起点，避免初始值不一致。
        Node(
            package='go2w_localization',
            executable='initial_pose_publisher',
            name='go2w_initial_pose_publisher',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'initial_x': float(initial['x']),
                         'initial_y': float(initial['y']), 'initial_yaw': float(initial['yaw'])}],
        ),

        # Markerless LiDAR RANSAC shelf docking
        # 停靠节点按航点参数中的距离与角度容差配置，独立于普通点选导航。
        Node(
            package='go2w_docking',
            executable='lidar_docking',
            name='go2w_lidar_docking',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, **{
                name: float(docking[name]) for name in ('target_distance', 'dist_tol', 'angle_tol_deg')
            }}],
        ),

        # Safety multiplexer & geofence (outputs gated /cmd_vel)
        # 安全监控节点汇集速度请求、急停信号及场地边界配置，发布最终指令。
        Node(
            package='go2w_safety',
            executable='safety_monitor',
            name='go2w_safety_monitor',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'geofence_enabled': geofence_enabled,
                'require_live_sensors': field_mode,
                **{name: float(arena[name]) for name in (
                    'geofence_x_min', 'geofence_x_max', 'geofence_y_min', 'geofence_y_max',
                    'chassis_half_x', 'chassis_half_y',
                )},
            }],
        ),

        # RViz2
        # 打开工程保存的 RViz 布局，查看激光、定位、路径与代价地图。
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(bringup_dir, 'rviz', 'go2w_navigation.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(use_rviz),
        ),
    ]
