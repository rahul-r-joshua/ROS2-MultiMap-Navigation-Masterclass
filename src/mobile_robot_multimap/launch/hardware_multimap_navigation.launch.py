#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Hardware Master Launch File: Real Robot Multi-Map Navigation (Pi / Edge)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Runs the Workshop 4 stack with use_sim_time:=false on physical hardware:
  - Optional mobile_robot_bringup real_robot.launch.py (serial bridge, diff_drive, URDF, twist_mux)
  - map_server + AMCL (multimap_amcl.yaml)
  - Nav2 (multimap_nav2_params.yaml with door_barrier_layer & keepout_zones)
  - multi_map_navigator + battery_dock_manager (C++ default or Python)
================================================================================
"""

import os
import sqlite3
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _lookup_room_map(db_path: str, room_name: str) -> str:
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute("SELECT map_yaml FROM rooms WHERE name = ? LIMIT 1;", (room_name,))
    row = cur.fetchone()
    conn.close()
    return row[0] if row else f"{room_name}_map.yaml"


def launch_setup(context, *args, **kwargs):
    pkg_loc = get_package_share_directory('mobile_robot_localization')
    pkg_nav = get_package_share_directory('mobile_robot_navigation')
    pkg_bringup = get_package_share_directory('mobile_robot_bringup')
    pkg_multimap = get_package_share_directory('mobile_robot_multimap')

    initial_map = context.perform_substitution(LaunchConfiguration('initial_map')).strip()
    include_base = context.perform_substitution(LaunchConfiguration('include_base')).strip().lower() in ('true', '1', 'yes')
    launch_lidar = context.perform_substitution(LaunchConfiguration('launch_lidar')).strip().lower() in ('true', '1', 'yes')
    lidar_model = context.perform_substitution(LaunchConfiguration('lidar_model')).strip().lower()
    lidar_port = context.perform_substitution(LaunchConfiguration('lidar_port')).strip()
    launch_camera = context.perform_substitution(LaunchConfiguration('launch_camera')).strip().lower() in ('true', '1', 'yes')
    video_device = context.perform_substitution(LaunchConfiguration('video_device')).strip()
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    port = context.perform_substitution(LaunchConfiguration('port')).strip()
    baudrate = context.perform_substitution(LaunchConfiguration('baudrate')).strip()

    use_py = context.perform_substitution(LaunchConfiguration('use_py')).strip().lower()
    use_cpp = context.perform_substitution(LaunchConfiguration('use_cpp')).strip().lower()
    lang = context.perform_substitution(LaunchConfiguration('lang')).strip().lower()
    run_python = (use_py in ('true', '1', 'yes')) or (use_cpp in ('false', '0', 'no')) or (lang in ('py', 'python'))

    nav_exec = 'multi_map_navigator.py' if run_python else 'multi_map_navigator'
    bat_exec = 'battery_dock_manager.py' if run_python else 'battery_dock_manager'

    full_runtime_minutes = float(context.perform_substitution(LaunchConfiguration('full_runtime_minutes')))
    charge_time_seconds = float(context.perform_substitution(LaunchConfiguration('charge_time_seconds')))
    low_battery_threshold = float(context.perform_substitution(LaunchConfiguration('low_battery_threshold')))
    dock_resume_threshold = float(context.perform_substitution(LaunchConfiguration('dock_resume_threshold')))
    initial_battery = float(context.perform_substitution(LaunchConfiguration('initial_battery')))
    max_speed = float(context.perform_substitution(LaunchConfiguration('max_speed')))
    reset_doors = context.perform_substitution(LaunchConfiguration('reset_doors_on_startup')).strip().lower() in ('true', '1', 'yes')
    reset_zones = context.perform_substitution(LaunchConfiguration('reset_zones_on_startup')).strip().lower() in ('true', '1', 'yes')

    db_path = os.path.join(pkg_multimap, 'database', 'wormholes.db')
    maps_dir = os.path.join(pkg_multimap, 'maps')
    full_map_yaml = os.path.join(maps_dir, _lookup_room_map(db_path, initial_map))

    nav_params_path = os.path.join(pkg_multimap, 'config', 'multimap_nav2_params.yaml')
    amcl_config_path = os.path.join(pkg_multimap, 'config', 'multimap_amcl.yaml')
    rviz_config_path = os.path.join(pkg_multimap, 'rviz', 'multimap_navigation.rviz')
    bt_xml_path = os.path.join(pkg_nav, 'behavior_tree', 'simple_navigation_w_replanning_and_recoveries.xml')
    if not os.path.exists(bt_xml_path):
        bt_xml_path = '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml'

    configured_params = RewrittenYaml(
        source_file=nav_params_path,
        root_key='',
        param_rewrites={
            'use_sim_time': 'false',
            'autostart': 'true',
            'default_nav_to_pose_bt_xml': bt_xml_path,
            'default_bt_xml_filename': bt_xml_path,
        },
        convert_types=True,
    )

    actions = [SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1')]

    if include_base:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'real_robot.launch.py')),
                launch_arguments={
                    'port': port,
                    'baudrate': baudrate,
                    'use_cpp': 'false' if run_python else 'true',
                    'launch_rviz': 'false',
                }.items(),
            )
        )

    if launch_lidar:
        if lidar_model == 'ydlidar':
            pkg_lidar = get_package_share_directory('ydlidar_ros2_driver')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_lidar, 'launch', 'ydlidar_launch.py'))
                )
            )
        else:
            pkg_lidar = get_package_share_directory('rplidar_ros')
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_lidar, 'launch', 'rplidar_a1_launch.py')),
                    launch_arguments={
                        'serial_port': lidar_port,
                        'frame_id': 'lidar_link',
                    }.items(),
                )
            )

    if launch_camera:
        actions.append(
            Node(
                package='v4l2_camera',
                executable='v4l2_camera_node',
                name='v4l2_camera',
                output='screen',
                parameters=[{
                    'video_device': video_device,
                    'camera_frame_id': 'camera_optical_link',
                }],
                remappings=[
                    ('/image_raw', '/camera/image_raw'),
                    ('/camera_info', '/camera/camera_info'),
                ],
            )
        )

    actions.append(
        TimerAction(
            period=2.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_loc, 'launch', 'global_localization.launch.py')),
                    launch_arguments={
                        'use_sim_time': 'false',
                        'map': full_map_yaml,
                        'amcl_config': amcl_config_path,
                        'autostart': 'true',
                    }.items(),
                )
            ],
        )
    )

    nav_remaps = [('/cmd_vel', '/cmd_vel_nav')]
    actions.append(
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='nav2_controller', executable='controller_server', name='controller_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_planner', executable='planner_server', name='planner_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_behaviors', executable='behavior_server', name='behavior_server',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
                    output='screen', parameters=[configured_params],
                    remappings=nav_remaps + [
                        ('/goal_pose', '/bt_navigator/goal_pose_unused'),
                        ('/navigate_to_pose/_action/send_goal', '/bt_navigator/navigate_to_pose/_action/send_goal'),
                        ('/navigate_to_pose/_action/cancel_goal', '/bt_navigator/navigate_to_pose/_action/cancel_goal'),
                        ('/navigate_to_pose/_action/get_result', '/bt_navigator/navigate_to_pose/_action/get_result'),
                        ('/navigate_to_pose/_action/feedback', '/bt_navigator/navigate_to_pose/_action/feedback'),
                        ('/navigate_to_pose/_action/status', '/bt_navigator/navigate_to_pose/_action/status'),
                    ],
                ),
                Node(
                    package='nav2_waypoint_follower', executable='waypoint_follower', name='waypoint_follower',
                    output='screen', parameters=[configured_params], remappings=nav_remaps,
                ),
                Node(
                    package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[
                        {'use_sim_time': False},
                        {'autostart': True},
                        {'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']},
                        {'bond_timeout': 10.0},
                        {'attempt_respawn_reconnection': True},
                    ],
                ),
            ],
        )
    )

    actions.append(
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='mobile_robot_multimap', executable=nav_exec, name='multi_map_navigator',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'database_path': db_path,
                        'maps_directory': maps_dir,
                        'initial_map': initial_map,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'dock_resume_threshold': dock_resume_threshold,
                        'max_speed': max_speed,
                        'reset_doors_on_startup': reset_doors,
                        'reset_zones_on_startup': reset_zones,
                        'bt_nav_action_name': '/bt_navigator/navigate_to_pose',
                    }],
                ),
                Node(
                    package='mobile_robot_multimap', executable=bat_exec, name='battery_dock_manager',
                    output='screen',
                    parameters=[{
                        'use_sim_time': False,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'battery_percentage': initial_battery,
                    }],
                ),
            ],
        )
    )

    if use_rviz:
        actions.append(
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='rviz2', executable='rviz2', name='rviz2',
                        output='screen', arguments=['-d', rviz_config_path],
                        parameters=[{'use_sim_time': False}],
                        additional_env={'QT_QPA_PLATFORM': 'xcb'},
                        respawn=True,
                        respawn_delay=2.0,
                    )
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('initial_map', default_value='hall', description='Starting room name in wormholes.db'),
        DeclareLaunchArgument('include_base', default_value='true', description='Include real_robot.launch.py base drivers'),
        DeclareLaunchArgument('launch_lidar', default_value='false', description='Optionally start 2D LiDAR driver node'),
        DeclareLaunchArgument('lidar_model', default_value='rplidar', description='LiDAR driver model: rplidar or ydlidar'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/rplidar', description='LiDAR serial port (/dev/rplidar or /dev/ttyUSB1)'),
        DeclareLaunchArgument('launch_camera', default_value='false', description='Optionally start v4l2_camera node for AprilTag docking'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0', description='USB/CSI camera video device path'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='Arduino/ESP32 serial port'),
        DeclareLaunchArgument('baudrate', default_value='115200', description='Serial baud rate'),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Launch RViz2 (false on headless Raspberry Pi)'),
        DeclareLaunchArgument('use_cpp', default_value='true', description='Use C++ multi_map_navigator & battery_dock_manager'),
        DeclareLaunchArgument('use_py', default_value='false', description='Set true to use Python rclpy implementations'),
        DeclareLaunchArgument('lang', default_value='', description='Optional alias: cpp or py'),
        DeclareLaunchArgument('full_runtime_minutes', default_value='7.0'),
        DeclareLaunchArgument('charge_time_seconds', default_value='30.0'),
        DeclareLaunchArgument('low_battery_threshold', default_value='15.0'),
        DeclareLaunchArgument('dock_resume_threshold', default_value='95.0'),
        DeclareLaunchArgument('initial_battery', default_value='100.0'),
        DeclareLaunchArgument('max_speed', default_value='0.35'),
        DeclareLaunchArgument('reset_doors_on_startup', default_value='true'),
        DeclareLaunchArgument('reset_zones_on_startup', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
