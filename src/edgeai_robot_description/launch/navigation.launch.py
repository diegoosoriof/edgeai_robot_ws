"""SLAM and Nav2 only, on the real robot's drivers, for goals from RViz's 2D Goal Pose.

Uses part1.launch.py's hardware navigation settings. No explorer, perception or
recorder. Run it on the robot (not over Wi-Fi), in the robot's ROS domain:

    EDGEAI_RUNTIME=hardware source ./setup_workspace.bash
    ros2 launch edgeai_robot_description navigation.launch.py

SLAM and Nav2 start automatically; goals on /goal_pose go to Nav2.
"""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_part1():
    spec = importlib.util.spec_from_file_location('part1_launch', Path(__file__).with_name('part1.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_navigation(context):
    part1 = load_part1()
    share = Path(get_package_share_directory('edgeai_robot_description'))
    args = context.launch_configurations
    odom_frame, base_frame = args['odom_frame'], args['base_frame']
    part1.validate_frames(odom_frame, base_frame)
    clock = {'use_sim_time': False}
    nav_file = part1.navigation_config(
        share / 'config/part1_nav2_params.yaml', clock,
        {'robot1/base_footprint': base_frame, 'robot1/odom': odom_frame},
        {'/robot1/scan': args['scan_topic'], '/robot1/odom': args['odom_topic'],
         '/robot1/cmd_vel': args['cmd_vel_topic']})
    nav_nodes = (
        ('controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('smoother', 'smoother_server', []),
        ('planner', 'planner_server', []),
        ('behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('collision_monitor', 'collision_monitor', []),
        ('bt_navigator', 'bt_navigator', []),
    )
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: nav_file.unlink(missing_ok=True))),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[str(share / 'config/part1_slam_toolbox.yaml'), clock, {
                 'odom_frame': odom_frame, 'base_frame': base_frame, 'scan_topic': args['scan_topic'],
                 'use_lifecycle_manager': False, 'enable_interactive_mode': False}]),
        # No bond: slam_toolbox does not create one without its own lifecycle manager option.
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_slam',
             output='screen', parameters=[clock, {'autostart': True, 'bond_timeout': 0.0,
                                                  'node_names': ['slam_toolbox']}]),
        *[Node(package=f'nav2_{package}', executable=name, name=name, output='screen',
               parameters=[str(nav_file)], remappings=remappings) for package, name, remappings in nav_nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[clock, {'autostart': True, 'bond_timeout': 10.0,
                                 'node_names': [name for _, name, _ in nav_nodes]}]),
        Node(package='rviz2', executable='rviz2', name='navigation_rviz', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_rviz')),
             arguments=['-d', str(share / 'rviz/navigation.rviz')], parameters=[clock]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('scan_topic', default_value='/lidar/scan'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('enable_rviz', default_value='false', choices=['true', 'false'],
                              description='Start RViz here; usually run it on a laptop instead'),
        OpaqueFunction(function=launch_navigation),
    ])
