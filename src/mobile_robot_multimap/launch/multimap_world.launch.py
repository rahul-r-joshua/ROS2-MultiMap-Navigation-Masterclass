#!/usr/bin/env python3
"""
================================================================================
Workshop 4 Standalone World & Robot Spawner Launch File (mobile_robot_multimap)
--------------------------------------------------------------------------------
Author & Maintainer: Rahul Ramasamy
GitHub: https://github.com/rahul-r-joshua
Portfolio: https://rahul-r-joshua.github.io/portfolio/
LinkedIn: https://www.linkedin.com/in/rahul-ramasamy-in/
Email: rahul.r.joshua123@gmail.com

Workshop Edition for ROS 2 Mobile Robotics Workshop.
Leaves Workshop 1-3 description/bringup packages completely unmodified while supporting:
  - sim:=classic | ign | gz
  - spawn_x / spawn_y / spawn_yaw inside big_home.world
  - gui:=true|false, use_rviz:=true|false, safety_zone:=none|py|cpp
================================================================================
"""

import atexit
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_shutdown_triggered = False


def _on_shutdown(_event, _context):
    global _shutdown_triggered
    _shutdown_triggered = True


def _cleanup_sim_processes():
    if not _shutdown_triggered:
        return
    for sig in ('-TERM', '-KILL'):
        for proc in ('gzserver', 'gzclient', 'parameter_bridge'):
            subprocess.run(['pkill', sig, '-x', proc], capture_output=True)
        for pattern in ('ign gazebo', 'gz sim', 'ign_gazebo', 'ruby.*ign', 'ruby.*gz'):
            subprocess.run(['pkill', sig, '-f', pattern], capture_output=True)
        time.sleep(0.15)


def _prepend_env(var_name: str, extra_path: str):
    existing = os.environ.get(var_name, '')
    parts = [p for p in existing.split(':') if p]
    if extra_path not in parts:
        parts.insert(0, extra_path)
    return SetEnvironmentVariable(var_name, ':'.join(parts))


def launch_setup(context, *args, **kwargs):
    desc_pkg = get_package_share_directory('mobile_robot_description')
    ctrl_pkg = get_package_share_directory('mobile_robot_controller')
    bringup_pkg = get_package_share_directory('mobile_robot_bringup')
    multimap_pkg = get_package_share_directory('mobile_robot_multimap')

    sim = context.perform_substitution(LaunchConfiguration('sim')).strip().lower()
    raw_world = context.perform_substitution(LaunchConfiguration('world')).strip()
    gui = context.perform_substitution(LaunchConfiguration('gui')).strip().lower() in ('true', '1', 'yes')
    use_rviz = context.perform_substitution(LaunchConfiguration('use_rviz')).strip().lower() in ('true', '1', 'yes')
    use_sim_time = context.perform_substitution(LaunchConfiguration('use_sim_time')).strip().lower() in ('true', '1', 'yes')
    safety_zone = context.perform_substitution(LaunchConfiguration('safety_zone')).strip().lower()
    spawn_x = context.perform_substitution(LaunchConfiguration('spawn_x')).strip()
    spawn_y = context.perform_substitution(LaunchConfiguration('spawn_y')).strip()
    spawn_yaw = context.perform_substitution(LaunchConfiguration('spawn_yaw')).strip()

    if os.path.isabs(raw_world) and os.path.exists(raw_world):
        world_path = raw_world
    elif raw_world in ('big_home', 'big_home.world', ''):
        world_path = os.path.join(multimap_pkg, 'worlds', 'big_home.world')
    else:
        cand = os.path.join(multimap_pkg, 'worlds', raw_world if raw_world.endswith('.world') else f'{raw_world}.world')
        world_path = cand if os.path.exists(cand) else os.path.join(multimap_pkg, 'worlds', 'big_home.world')

    models_dir = os.path.join(multimap_pkg, 'models')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'mobile_robot.urdf.xacro')
    is_ign = 'true' if sim in ('ign', 'gz') else 'false'

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, f' is_ignition:={is_ign}', ' use_ros2_control:=true']),
        value_type=str,
    )

    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
    )

    actions = [
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        _prepend_env('GAZEBO_MODEL_PATH', models_dir),
        _prepend_env('IGN_GAZEBO_RESOURCE_PATH', models_dir),
        _prepend_env('GZ_SIM_RESOURCE_PATH', models_dir),
        rsp_node,
    ]

    if sim == 'classic':
        pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
                launch_arguments={'world': world_path, 'gui': 'true' if gui else 'false'}.items(),
            )
        )
        actions.append(
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', 'robot_description',
                    '-entity', 'four_wheel_robot',
                    '-x', spawn_x,
                    '-y', spawn_y,
                    '-z', '0.05',
                    '-Y', spawn_yaw,
                ],
                output='screen',
                sigterm_timeout='2',
                sigkill_timeout='2',
            )
        )
    else:
        ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
        gz_args = f"-r {world_path}" if gui else f"-r -s {world_path}"
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
                launch_arguments={'gz_args': gz_args}.items(),
            )
        )
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    Node(
                        package='ros_gz_sim',
                        executable='create',
                        output='screen',
                        arguments=[
                            '-topic', 'robot_description',
                            '-name', 'four_wheel_robot',
                            '-x', spawn_x,
                            '-y', spawn_y,
                            '-z', '0.05',
                            '-Y', spawn_yaw,
                        ],
                        sigterm_timeout='2',
                        sigkill_timeout='2',
                    )
                ],
            )
        )
        actions.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                output='screen',
                arguments=[
                    '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                    '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                    '/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
                    '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
                    '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
                    '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                ],
                parameters=[{'use_sim_time': True}],
                sigterm_timeout='2',
                sigkill_timeout='2',
            )
        )

    actions.append(
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'ros2_controller.launch.py')),
                    launch_arguments={'use_sim_time': 'true' if use_sim_time else 'false'}.items(),
                )
            ],
        )
    )

    actions.append(
        TimerAction(
            period=4.5,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'joystick_teleop.launch.py')),
                    launch_arguments={
                        'use_sim_time': 'true' if use_sim_time else 'false',
                        'cmd_vel_out': 'cmd_vel_raw' if safety_zone in ('py', 'cpp') else 'cmd_vel',
                    }.items(),
                )
            ],
        )
    )

    if safety_zone in ('py', 'cpp'):
        actions.append(
            TimerAction(
                period=5.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(bringup_pkg, 'launch', 'safety_zone.launch.py')),
                        launch_arguments={
                            'use_sim_time': 'true' if use_sim_time else 'false',
                            'use_cpp': 'true' if safety_zone == 'cpp' else 'false',
                        }.items(),
                    )
                ],
            )
        )

    if use_rviz:
        rviz_delay = 10.0 if sim == 'classic' else 6.0
        actions.append(
            TimerAction(
                period=rviz_delay,
                actions=[
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        name='rviz2',
                        arguments=['-d', os.path.join(desc_pkg, 'rviz', 'simulation.rviz')],
                        parameters=[{'use_sim_time': use_sim_time}],
                        output='screen',
                    )
                ],
            )
        )

    atexit.register(_cleanup_sim_processes)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='classic', description='classic, ign, or gz'),
        DeclareLaunchArgument('world', default_value='big_home', description='World name or path'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('safety_zone', default_value='none'),
        RegisterEventHandler(OnShutdown(on_shutdown=_on_shutdown)),
        OpaqueFunction(function=launch_setup),
    ])
