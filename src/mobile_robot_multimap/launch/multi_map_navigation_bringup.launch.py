#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Master Launch File: Multi-Map Home Navigation & Battery Auto-Docking
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Uses dedicated mobile_robot_multimap configs/launch/rviz without modifying
Workshop 1-3 packages.
================================================================================
"""

import os
import sqlite3
import subprocess
import time
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _cleanup_stale_multimap_nodes():
    targets = {
        'multi_map_navigator', 'multi_map_navigator.py',
        'battery_dock_manager', 'battery_dock_manager.py',
        'amcl', 'bt_navigator', 'controller_server',
        'planner_server', 'behavior_server', 'map_server',
        'waypoint_follower', 'lifecycle_manager',
        'twist_mux', 'twist_relay.py', 'joy_node', 'teleop_node',
    }
    try:
        out = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True)
    except Exception:
        return
    my_pid = os.getpid()
    for line in out.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) < 2:
            continue
        pid = int(parts[0])
        if pid == my_pid:
            continue
        argv = parts[1].split()
        if not argv:
            continue
        exe = os.path.basename(argv[0])
        is_direct = exe in targets
        is_py_node = (
            exe.startswith('python')
            and len(argv) > 1
            and os.path.basename(argv[1]) != 'ros2'
            and any(os.path.basename(tok) in targets for tok in argv[1:] if not tok.startswith('-'))
        )
        if is_direct or is_py_node:
            subprocess.run(['kill', '-TERM', str(pid)], capture_output=True)
    time.sleep(0.2)


def _lookup_room_info(db_path: str, room_name: str):
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute(
        "SELECT map_yaml, spawn_x, spawn_y FROM rooms WHERE name = ? LIMIT 1;",
        (room_name,),
    )
    row = cur.fetchone()
    conn.close()
    if not row:
        return f"{room_name}_map.yaml", 0.0, 0.0
    return row[0], float(row[1]), float(row[2])


def launch_setup(context, *args, **kwargs):
    _cleanup_stale_multimap_nodes()
    pkg_loc = get_package_share_directory('mobile_robot_localization')
    pkg_nav = get_package_share_directory('mobile_robot_navigation')
    pkg_bringup = get_package_share_directory('mobile_robot_bringup')
    pkg_multimap = get_package_share_directory('mobile_robot_multimap')

    initial_map = context.perform_substitution(LaunchConfiguration('initial_map')).strip()
    sim = context.perform_substitution(LaunchConfiguration('sim')).strip().lower()
    is_hardware = sim in ('hardware', 'real')
    raw_use_sim_time = context.perform_substitution(LaunchConfiguration('use_sim_time')).strip().lower()
    use_sim_time = 'false' if (is_hardware and raw_use_sim_time == 'auto') else (
        'false' if is_hardware else ('true' if raw_use_sim_time in ('auto', 'true', '1', 'yes') else 'false')
    )
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    gui = context.perform_substitution(LaunchConfiguration('gui')).strip()
    safety_zone = context.perform_substitution(LaunchConfiguration('safety_zone')).strip()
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

    sim_time_bool = use_sim_time.lower() in ('true', '1', 'yes')
    db_path = os.path.join(pkg_multimap, 'database', 'wormholes.db')
    maps_dir = os.path.join(pkg_multimap, 'maps')
    map_yaml, spawn_x, spawn_y = _lookup_room_info(db_path, initial_map)
    full_map_yaml = os.path.join(maps_dir, map_yaml)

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
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'default_nav_to_pose_bt_xml': bt_xml_path,
            'default_bt_xml_filename': bt_xml_path,
        },
        convert_types=True,
    )

    if is_hardware:
        sim_world = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_bringup, 'launch', 'hardware_robot.launch.py')),
            launch_arguments={
                'port': port,
                'baudrate': baudrate,
                'use_cpp': 'false' if run_python else 'true',
                'launch_rviz': 'false',
            }.items(),
        )
    else:
        sim_world = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_multimap, 'launch', 'multimap_world.launch.py')),
            launch_arguments={
                'sim': sim,
                'world': 'big_home',
                'spawn_x': str(spawn_x),
                'spawn_y': str(spawn_y),
                'spawn_yaw': '0.0',
                'gui': gui,
                'use_rviz': 'false',
                'use_sim_time': use_sim_time,
                'safety_zone': safety_zone,
            }.items(),
        )

    localization = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_loc, 'launch', 'global_localization.launch.py')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'map': full_map_yaml,
                    'amcl_config': amcl_config_path,
                    'autostart': 'true',
                }.items(),
            )
        ],
    )

    nav_remaps = [('/cmd_vel', '/cmd_vel_nav')]
    nav_nodes = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps + [
                    ('/goal_pose', '/bt_navigator/goal_pose_unused'),
                    ('/navigate_to_pose/_action/send_goal', '/bt_navigator/navigate_to_pose/_action/send_goal'),
                    ('/navigate_to_pose/_action/cancel_goal', '/bt_navigator/navigate_to_pose/_action/cancel_goal'),
                    ('/navigate_to_pose/_action/get_result', '/bt_navigator/navigate_to_pose/_action/get_result'),
                    ('/navigate_to_pose/_action/feedback', '/bt_navigator/navigate_to_pose/_action/feedback'),
                    ('/navigate_to_pose/_action/status', '/bt_navigator/navigate_to_pose/_action/status'),
                ],
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[configured_params],
                remappings=nav_remaps,
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {'use_sim_time': sim_time_bool},
                    {'autostart': True},
                    {'node_names': ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']},
                    {'bond_timeout': 10.0},
                    {'attempt_respawn_reconnection': True},
                ],
                sigterm_timeout='3',
                sigkill_timeout='2',
            ),
        ],
    )

    multimap_actions = [
        Node(
            package='mobile_robot_multimap',
            executable=nav_exec,
            name='multi_map_navigator',
            output='screen',
            parameters=[
                {
                    'use_sim_time': sim_time_bool,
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
                }
            ],
        ),
    ]
    bat_exec_path = os.path.join(
        get_package_prefix('mobile_robot_multimap'),
        'lib',
        'mobile_robot_multimap',
        bat_exec,
    )
    if os.path.exists(bat_exec_path):
        multimap_actions.append(
            Node(
                package='mobile_robot_multimap',
                executable=bat_exec,
                name='battery_dock_manager',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': sim_time_bool,
                        'full_runtime_minutes': full_runtime_minutes,
                        'charge_time_seconds': charge_time_seconds,
                        'low_battery_threshold': low_battery_threshold,
                        'battery_percentage': initial_battery,
                    }
                ],
            )
        )
    multimap_nodes = TimerAction(
        period=5.0,
        actions=multimap_actions,
    )

    actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        sim_world,
        localization,
        nav_nodes,
        multimap_nodes,
    ]

    if use_rviz:
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        name='rviz2',
                        output='screen',
                        arguments=['-d', rviz_config_path],
                        parameters=[{'use_sim_time': sim_time_bool}],
                        additional_env={'QT_QPA_PLATFORM': 'xcb'},
                        respawn=True,
                        respawn_delay=2.0,
                    )
                ],
            )
        )

    if abs(spawn_x) > 1e-3 or abs(spawn_y) > 1e-3:
        pose_yaml = (
            f"{{header: {{frame_id: 'map'}}, pose: {{pose: {{position: {{x: {spawn_x}, y: {spawn_y}, z: 0.0}}, "
            f"orientation: {{w: 1.0}}}}}}}}"
        )
        actions.append(
            TimerAction(
                period=6.5,
                actions=[
                    ExecuteProcess(
                        cmd=['ros2', 'topic', 'pub', '/initialpose',
                             'geometry_msgs/msg/PoseWithCovarianceStamped', pose_yaml, '--once'],
                        output='log',
                    )
                ],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('initial_map', default_value='hall', description='Starting room name in wormholes.db'),
        DeclareLaunchArgument('sim', default_value='classic', description='Backend: classic, ign, gz, or hardware'),
        DeclareLaunchArgument('use_sim_time', default_value='auto', description='Use simulation clock (auto: true for sim, false for hardware)'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0', description='Serial port for real hardware (sim:=hardware)'),
        DeclareLaunchArgument('baudrate', default_value='115200', description='Serial baud rate for real hardware (sim:=hardware)'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Launch RViz2'),
        DeclareLaunchArgument('gui', default_value='true', description='Launch Gazebo GUI'),
        DeclareLaunchArgument('safety_zone', default_value='none', description='Safety zone node (py, cpp, or none)'),
        DeclareLaunchArgument('use_cpp', default_value='true', description='Use C++ multi_map_navigator & battery_dock_manager (default true)'),
        DeclareLaunchArgument('use_py', default_value='false', description='Set true to use Python rclpy implementations'),
        DeclareLaunchArgument('lang', default_value='', description='Optional alias: cpp or py'),
        DeclareLaunchArgument('full_runtime_minutes', default_value='7.0', description='Full battery runtime in minutes (dynamically changeable)'),
        DeclareLaunchArgument('charge_time_seconds', default_value='30.0', description='0->100% fast charge duration in seconds (dynamically changeable)'),
        DeclareLaunchArgument('low_battery_threshold', default_value='15.0', description='Low battery auto-dock trigger percentage'),
        DeclareLaunchArgument('dock_resume_threshold', default_value='95.0', description='Battery % before resuming queued mission after dock charge'),
        DeclareLaunchArgument('initial_battery', default_value='100.0', description='Initial battery percentage'),
        DeclareLaunchArgument('max_speed', default_value='0.35', description='Maximum navigation linear speed m/s (dynamically changeable)'),
        DeclareLaunchArgument('reset_doors_on_startup', default_value='true', description='Reset all doors to OPEN when navigator starts'),
        DeclareLaunchArgument('reset_zones_on_startup', default_value='true', description='Clear temporary zones and disable defaults on startup (set false to persist)'),
        OpaqueFunction(function=launch_setup),
    ])
