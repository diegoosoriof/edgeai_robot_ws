"""Localize one robot using its own scan and TF and a common map."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def localizer(context):
    args = context.launch_configurations
    odom_frame, base_frame = args['odom_frame'], args['base_frame']
    if (len({'map', odom_frame, base_frame}) != 3
            or any(not frame or frame.startswith('/') or any(c.isspace() for c in frame)
                   for frame in (odom_frame, base_frame))):
        raise ValueError('Provide the distinct, measured odometry and base TF frames')

    namespace = 'part1_localization'
    map_topic = args['map_topic']
    clock = {'use_sim_time': args['use_sim_time'] == 'true'}
    nodes = []
    lifecycle = ['amcl']
    if args['map_yaml']:
        # Use a separate topic for standalone/recovery mode, so a live map
        # relayed on the normal topic cannot replace the frozen map.
        map_topic = f'/{namespace}/frozen_map'
        nodes.append(Node(package='nav2_map_server', executable='map_server', namespace=namespace,
                          name='map_server', output='screen', parameters=[clock, {
                              'yaml_filename': args['map_yaml'], 'topic_name': map_topic, 'frame_id': 'map',
                          }]))
        lifecycle.insert(0, 'map_server')
    return [
        *nodes,
        Node(package='nav2_amcl', executable='amcl', namespace=namespace, name='amcl',
             output='screen', parameters=[clock, {
                 'map_topic': map_topic, 'scan_topic': args['scan_topic'],
                 'base_frame_id': base_frame, 'odom_frame_id': odom_frame, 'global_frame_id': 'map',
                 'set_initial_pose': False, 'min_particles': 3000, 'max_particles': 12000,
             }]),
        Node(package='edgeai_aruco', executable='scan_initializer', namespace=namespace,
             output='screen', parameters=[clock, {
                 'base_frame': base_frame, 'map_topic': map_topic, 'scan_topic': args['scan_topic'],
                 'min_known_area': float(args['min_localization_area']),
                 'min_support': .68, 'recheck_period': 4., 'mapped_robots': True,
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=namespace,
             name='localization_lifecycle_manager', output='screen',
             parameters=[clock, {'autostart': True, 'node_names': lifecycle}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_frame'),
        DeclareLaunchArgument('base_frame'),
        DeclareLaunchArgument('scan_topic', default_value='/lidar/scan'),
        DeclareLaunchArgument('map_topic', default_value='/part1/shared_map'),
        DeclareLaunchArgument('map_yaml', default_value='',
                              description='Optional frozen map.yaml for independent offline startup'),
        DeclareLaunchArgument('min_localization_area', default_value='20.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['false', 'true']),
        OpaqueFunction(function=localizer),
    ])
