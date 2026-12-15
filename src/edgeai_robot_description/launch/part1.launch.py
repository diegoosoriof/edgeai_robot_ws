"""Part 1 exploration on the simulated arena or on existing hardware drivers."""

from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

import yaml

from ament_index_python.packages import get_package_share_directory
from edgeai_aruco.part1_hardware import EXPLORER, EXPLORER_DOMAIN, NAV_ODOM, ROBOTS, cmd_vel_gain
from edgeai_aruco.stage1_upload import validate_ssh_target
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def hardware_navigation(gain):
    """Match the adapter's input units and keep the Dopey tuning at gain 10."""
    # The lookahead uses the commanded speed before the adapter applies its gain.
    time_scale = 1.2 * gain
    return {
        'controller_server': {
            'controller_frequency': 10.0,
            'FollowPath': {
                'desired_linear_vel': 0.14 / gain,
                'rotate_to_heading_angular_vel': 0.8 / gain,
                # Wide: the controller limits turning around the measured (unscaled) odometry rate.
                'max_angular_accel': 10.0,
                # Below about 0.04 duty the wheels do not move.
                'regulated_linear_scaling_min_speed': 0.06 / gain,
                'min_approach_linear_velocity': 0.06 / gain,
                'approach_velocity_scaling_dist': 0.3,
                'use_cost_regulated_linear_velocity_scaling': False,
                'max_allowed_time_to_collision_up_to_carrot': 1.0 * time_scale,
            },
        },
        'velocity_smoother': {
            'max_velocity': [0.14 / gain, 0.0, 0.8 / gain],
            'min_velocity': [-0.14 / gain, 0.0, -0.8 / gain],
            'max_accel': [1.0 / gain, 0.0, 5.0 / gain],
            'max_decel': [-1.0 / gain, 0.0, -5.0 / gain],
        },
        'collision_monitor': {'FootprintApproach': {'time_before_collision': 1.2 * time_scale}},
        'behavior_server': {'max_rotational_vel': 0.8 / gain,
                            'min_rotational_vel': 0.6 / gain,
                            'simulate_ahead_time': 2.0 * time_scale},
    }


def merge_settings(settings, overrides):
    for name, values in overrides.items():
        pending = [(settings[name]['ros__parameters'], values)]
        while pending:
            target, source = pending.pop()
            for key, value in source.items():
                if isinstance(value, dict):
                    pending.append((target[key], value))
                else:
                    target[key] = value


def hardware_fleet(path, count):
    if not path and count == 1:
        return []
    if not path:
        raise ValueError('Provide hardware_fleet_file for the parked robots')
    parked = yaml.safe_load(Path(path).expanduser().read_text())
    expected = [f'robot{index}' for index in range(2, count + 1)]
    if not isinstance(parked, dict) or set(parked) != set(expected):
        raise ValueError(f'hardware_fleet_file must configure the parked robots: {expected}')
    domains = {EXPLORER_DOMAIN}
    for robot in expected:
        entry = parked[robot]
        domain = entry.setdefault('domain_id', ROBOTS[robot][1])
        if type(domain) is not int or not 0 <= domain <= 232 or domain in domains:
            raise ValueError(f'{robot} needs a distinct ROS domain ID from 0 to 232')
        domains.add(domain)
        validate_frames(entry['odom_frame'], entry['base_frame'])
    return [(robot, parked[robot]) for robot in expected]


def validate_frames(*frames):
    if any(not isinstance(frame, str) or not frame or frame.startswith('/')
           or any(character.isspace() for character in frame) for frame in frames):
        raise ValueError('Set the hardware TF frame names without a leading slash (no guessed transforms)')
    if 'map' in frames or len(set(frames)) != len(frames):
        raise ValueError('The hardware frames must be distinct and cannot use the shared map frame')


def navigation_config(source, clock, frames, topics):
    settings = yaml.safe_load(source.read_text())
    replacements = frames | topics
    for name, node in settings.items():
        if name in ('local_costmap', 'global_costmap'):
            node = node[name]
        params = node['ros__parameters']
        pending = [params]
        while pending:
            section = pending.pop()
            for key, value in section.items():
                if isinstance(value, dict):
                    pending.append(value)
                elif isinstance(value, str) and value in replacements:
                    section[key] = replacements[value]
        params.update(clock)
    if replacements:
        merge_settings(settings, hardware_navigation(cmd_vel_gain()))
    with NamedTemporaryFile(mode='w', prefix='edgeai-part1-nav2-', suffix='.yaml', delete=False) as config:
        yaml.safe_dump(settings, config)
    return Path(config.name)


def launch_part1(context):
    share = Path(get_package_share_directory('edgeai_robot_description'))
    explorer_share = Path(get_package_share_directory('mrtsp_exploration_ros2'))
    args = context.launch_configurations
    hardware = args['mode'] == 'hardware'
    clock = {'use_sim_time': not hardware}
    starts = Path(args['robots_file'])
    catalog = args['target_catalog']
    count = int(args['robot_count'] or ('1' if hardware else '4'))
    if args['edge_ssh']:
        if not hardware or count != 1:
            raise ValueError('edge_ssh requires mode:=hardware robot_count:=1')
        validate_ssh_target(args['edge_ssh'])
    enable_rviz = args['enable_rviz'] or ('false' if hardware else 'true')
    parked = hardware_fleet(args['hardware_fleet_file'], count) if hardware else []
    robot_ids = (['robot1', *(robot for robot, _ in parked)] if hardware
                 else list(yaml.safe_load(starts.read_text()))[:count])
    min_localization_area = float(args['min_localization_area'])
    map_to_organizer = [float(value) for value in yaml.safe_load(
        LaunchConfiguration('map_to_organizer').perform(context))]
    if count not in range(1, 5) or len(robot_ids) != count or robot_ids[0] != 'robot1':
        raise ValueError('Stage 1 needs a spawn entry per robot, starting with the explorer robot1')
    odom_frame = args['odom_frame'] if hardware else 'robot1/odom'
    base_frame = args['base_frame'] if hardware else 'robot1/base_footprint'
    camera_frame = args['camera_frame'] if hardware else 'robot1/camera_optical_frame'
    scan_topic = args['scan_topic'] if hardware else '/robot1/scan'
    odom_topic = args['odom_topic'] if hardware else '/robot1/odom'
    if hardware:
        validate_frames(odom_frame, base_frame, camera_frame)
        if odom_topic == NAV_ODOM:
            raise ValueError(f'The driver odometry topic must be distinct from {NAV_ODOM}')
    base_frames = [base_frame, *(f'{robot}/base_footprint' for robot in robot_ids[1:])]
    odom_frames = [odom_frame, *(f'{robot}/odom' for robot in robot_ids[1:])]
    odom_topics = [odom_topic, *(f'/{robot}/odom' for robot in robot_ids[1:])]
    scan_topics = [scan_topic, *(f'/{robot}/scan' for robot in robot_ids[1:])]
    nav_nodes = (
        ('controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('smoother', 'smoother_server', []),
        ('planner', 'planner_server', []),
        ('behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('collision_monitor', 'collision_monitor', []),
        ('bt_navigator', 'bt_navigator', []),
    )
    localizers = []
    # Hardware localizers run on the parked robots, not on this host.
    for robot in (() if hardware else robot_ids[1:]):
        localizers.extend([
            Node(package='nav2_amcl', executable='amcl', namespace=robot, name='amcl', output='screen',
                 parameters=[clock, {'map_topic': '/map', 'scan_topic': 'scan',
                              'base_frame_id': f'{robot}/base_footprint', 'odom_frame_id': f'{robot}/odom',
                              'global_frame_id': 'map', 'set_initial_pose': False,
                              'min_particles': 3000, 'max_particles': 12000}]),
            Node(package='edgeai_aruco', executable='scan_initializer', namespace=robot, output='screen',
                 parameters=[clock, {'base_frame': f'{robot}/base_footprint',
                              'min_known_area': min_localization_area, 'min_support': .68,
                              'recheck_period': 4., 'mapped_robots': True}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 namespace=robot, name='localization_lifecycle_manager', output='screen',
                 parameters=[clock, {'autostart': True, 'node_names': ['amcl']}]),
        ])
    if hardware:
        aruco = Path(get_package_share_directory('edgeai_aruco'))
        markers = yaml.safe_load(Path(catalog).read_text())
        perception = [str(aruco / 'config/aruco.yaml'), clock]
        platform = [
            SetEnvironmentVariable('ROS_DOMAIN_ID', str(EXPLORER_DOMAIN)),
            LogInfo(msg=f'Hardware explorer robot1: {EXPLORER} on ROS domain {EXPLORER_DOMAIN}, '
                        f'expected /cmd_vel driver gain {cmd_vel_gain():g}'),
            Node(package='edgeai_aruco', executable='aruco_detector', namespace='robot1', output='screen',
                 parameters=[*perception, {
                     'dictionary': markers['dictionary'], 'marker_size': markers['marker_size'],
                     'image_topic': args['image_topic'], 'camera_info_topic': args['camera_info_topic'],
                     'input_frame': camera_frame, 'optical_frame': camera_frame,
                     'run_enabled_topic': '/part1/run_enabled',
                 }]),
            Node(package='edgeai_aruco', executable='aruco_registry', namespace='robot1', output='screen',
                 parameters=[*perception, {'registry_frame': 'map', 'run_enabled_topic': '/part1/run_enabled'}]),
            *[Node(package='edgeai_aruco', executable='part1_relay', namespace=robot, output='screen',
                   parameters=[{
                       'source_domain': entry['domain_id'],
                       'source_odom_topic': entry.get('odom_topic', '/odom'),
                       'source_scan_topic': entry.get('scan_topic', '/lidar/scan'),
                       'source_odom_frame': entry['odom_frame'], 'source_base_frame': entry['base_frame'],
                   }]) for robot, entry in parked],
        ]
    else:
        platform = [
            SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
            GroupAction(scoped=True, actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(share / 'launch/rescue_arena.launch.py')),
                    launch_arguments={
                        'robot_count': str(count), 'robots_file': str(starts),
                        'enable_rviz': 'false', 'enable_aruco': 'true', 'registry_frame': 'map',
                        'marker_catalog': catalog,
                        'explorer_only_perception': 'true',
                        'enable_registry': 'true', 'enable_world_anchor': 'false',
                        'registry_run_enabled_topic': '/part1/run_enabled',
                        'shutdown_on_gazebo_exit': 'false',
                        'gz_args': LaunchConfiguration('gz_args'),
                    }.items(),
                ),
            ]),
        ]
    frames = {'robot1/base_footprint': base_frame, 'robot1/odom': odom_frame}
    topics = {'/robot1/scan': scan_topic, '/robot1/odom': NAV_ODOM,
              '/robot1/cmd_vel': args['cmd_vel_topic']}
    nav_file = navigation_config(share / 'config/part1_nav2_params.yaml', clock,
                                 frames if hardware else {}, topics if hardware else {})
    rviz_config = share / 'rviz' / ('part1_hardware.rviz' if hardware else 'part1.rviz')
    rviz_remappings = [
        ('/lidar/scan', scan_topic),
        ('/realsense/color/image_raw', args['image_topic']),
    ] if hardware else []
    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, context: nav_file.unlink(missing_ok=True))),
        *platform,
        LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                      namespace='robot1', name='slam_toolbox', output='screen',
                      parameters=[str(share / 'config/part1_slam_toolbox.yaml'), clock,
                                  {'use_lifecycle_manager': False, 'odom_frame': odom_frame,
                                   'base_frame': base_frame, 'scan_topic': scan_topic,
                                   'enable_interactive_mode': False}],
                      remappings=[('map', '/map'), ('map_metadata', '/map_metadata')]),
        Node(package='edgeai_aruco', executable='part1_explorer', namespace='robot1',
             name='mrtsp_explorer', output='screen',
             parameters=[str(explorer_share / 'config/params.yaml'), clock, {
                 'map_topic': '/map',
                 'costmap_topic': '/global_costmap/costmap',
                 'local_costmap_topic': '/local_costmap/costmap',
                 'min_frontier_size_cells': 1,
                 'dilation_kernel_radius_cells': 0,
                 'occ_threshold': 99,
                 'return_to_start_on_complete': False,
                 'navigate_to_pose_action_name': '/navigate_to_pose',
                 'global_frame': 'map',
                 'robot_base_frame': base_frame,
             }]),
        *[Node(package=f'nav2_{package}', executable=name, name=name, output='screen',
               parameters=[str(nav_file)], remappings=remappings) for package, name, remappings in nav_nodes],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[clock, {'autostart': False,
                          'node_names': [name for _, name, _ in nav_nodes]}]),
        *localizers,
        Node(package='edgeai_aruco', executable='part1_recorder',
             name='part1_recorder', output='screen',
             parameters=[clock, {
                 'robot_ids': robot_ids,
                 'base_frames': base_frames, 'odom_frames': odom_frames,
                 'odom_topics': odom_topics, 'scan_topics': scan_topics,
                 'camera_frame': camera_frame,
                 'image_topic': args['image_topic'], 'camera_info_topic': args['camera_info_topic'],
                 'cmd_vel_topic': args['cmd_vel_topic'],
                 'target_catalog': catalog,
                 'edge_ssh': ParameterValue(LaunchConfiguration('edge_ssh'), value_type=str),
                 'organizer_frame': ParameterValue(LaunchConfiguration('organizer_frame'), value_type=str),
                 'map_to_organizer': map_to_organizer,
                 'output_root': LaunchConfiguration('output_root'),
             }]),
        Node(package='rviz2', executable='rviz2', name='part1_rviz',
             output='screen', condition=IfCondition(enable_rviz),
             arguments=['-d', str(rviz_config)], remappings=rviz_remappings,
             parameters=[clock]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('edgeai_robot_description'))
    aruco = Path(get_package_share_directory('edgeai_aruco'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='simulation', choices=['simulation', 'hardware']),
        DeclareLaunchArgument('enable_rviz', default_value='', choices=['', 'true', 'false'],
                              description='Default: on in simulation, off in hardware mode for SSH'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        DeclareLaunchArgument('gz_partition', default_value=f'edgeai_part1_{uuid4().hex}'),
        DeclareLaunchArgument('output_root', default_value=str(Path.cwd() / 'runs/part1')),
        DeclareLaunchArgument('edge_ssh', default_value='',
                              description='Team SSH alias or user@host for automatic Robot 1 upload on finish'),
        DeclareLaunchArgument('robot_count', default_value='', choices=['', '1', '2', '3', '4']),
        DeclareLaunchArgument('robots_file', default_value=str(share / 'config/stage1_robots.yaml')),
        DeclareLaunchArgument('hardware_fleet_file', default_value=''),
        DeclareLaunchArgument('odom_frame', default_value=''),
        DeclareLaunchArgument('base_frame', default_value=''),
        DeclareLaunchArgument('camera_frame', default_value=''),
        DeclareLaunchArgument('scan_topic', default_value='/lidar/scan'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('image_topic', default_value='/realsense/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/realsense/color/camera_info'),
        DeclareLaunchArgument('target_catalog', default_value=str(aruco / 'config/stage1_targets.yaml')),
        DeclareLaunchArgument('organizer_frame', default_value=''),
        DeclareLaunchArgument('map_to_organizer', default_value='[0., 0., 0.]'),
        DeclareLaunchArgument('min_localization_area', default_value='20.0',
                              description='Simulation minimum mapped area (m²); set locally on hardware robots'),
        OpaqueFunction(function=launch_part1),
    ])
