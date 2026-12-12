"""Show the selected rescue robots; can attach to an already-running arena."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def visualize(context):
    share = Path(get_package_share_directory('edgeai_robot_description'))
    count = int(LaunchConfiguration('robot_count').perform(context))
    robots = yaml.safe_load(Path(LaunchConfiguration('robots_file').perform(context)).read_text())
    actions = []
    for name, pose in list(robots.items())[:count]:
        # Wheel odometry starts at zero at each spawn. These initial offsets
        # provide a shared visualization frame; odometry drift still applies.
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            namespace=name, name='spawn_odom_tf', output='screen',
            condition=IfCondition(LaunchConfiguration('enable_world_anchor')),
            parameters=[{'use_sim_time': True}],
            arguments=['--x', str(pose['x']), '--y', str(pose['y']), '--yaw', str(pose['yaw']),
                       '--frame-id', 'world', '--child-frame-id', f'{name}/odom'],
        ))
    config = 'rescue_arena_single.rviz' if count == 1 else 'rescue_arena.rviz'
    actions.append(Node(
        package='rviz2', executable='rviz2', name='rescue_rviz', output='screen',
        condition=IfCondition(LaunchConfiguration('enable_rviz')),
        parameters=[{'use_sim_time': True}],
        arguments=['-d', str(share / 'rviz' / config)],
    ))
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('edgeai_robot_description'))
    return LaunchDescription([
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('enable_world_anchor', default_value='true'),
        DeclareLaunchArgument('robot_count', default_value='2', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('robots_file', default_value=str(share / 'config/rescue_robots.yaml')),
        OpaqueFunction(function=visualize),
    ])
