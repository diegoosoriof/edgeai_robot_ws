"""One physical robot on its own ROS domain using the frozen map and Edge permits."""

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory

from edgeai_aruco.parked_edge import validate_run_id
from edgeai_aruco.part1_hardware import ROBOTS
from edgeai_aruco.stage1_upload import validate_ssh_target

from edgeai_rescue.edge_snapshot import read_frozen
from edgeai_rescue.launch_support import configure_traffic_navigation

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rclpy.validate_full_topic_name import validate_full_topic_name

import yaml


RAW = '/rescue/controller_cmd_vel'
SMOOTH = '/rescue/smoothed_cmd_vel'
MONITORED = '/rescue/nav_cmd_vel'
NAV_ODOM = '/rescue/nav_odom'


def validate_hardware(args, domain):
    """Check the robot, frames and verified submission before starting ROS processes."""
    robot = args['robot_id']
    if robot not in ROBOTS or domain != str(ROBOTS[robot][1]):
        raise ValueError(f'ROS_DOMAIN_ID does not match the hardware assignment for {robot}')
    validate_ssh_target(args['edge_ssh'])
    validate_run_id(args['run_id'])
    frames = [args['base_frame'], args['odom_frame']]
    if len(set(frames + ['map'])) != 3 or any(
            not frame or frame.startswith('/') or any(c.isspace() for c in frame) for frame in frames):
        raise ValueError('Provide distinct measured odometry and base TF frames without leading slashes')
    topics = [args[key] for key in ('cmd_vel_topic', 'scan_topic', 'odom_topic')]
    for topic in topics:
        validate_full_topic_name(topic)
    if len(set(topics)) != 3 or set(topics).intersection((RAW, SMOOTH, MONITORED, NAV_ODOM)):
        raise ValueError('Driver topics must be distinct from each other and the gated Nav2 velocity pipeline')

    path = Path(args['map_yaml'])
    if (not path.is_absolute() or path.name != 'map.yaml' or path.parent.name != 'submission'
            or path.parent.parent.name != args['run_id']):
        raise ValueError('Expected the absolute path to the selected run submission/map.yaml')
    data = read_frozen(path.parent)
    if data['frame_id'] != 'map' or args['map_revision'] != data['map_revision']:
        raise ValueError('Frozen map frame or revision mismatch')
    if not data['ready']:
        raise ValueError('The frozen submission requires all four localized robots')


def hardware_parameters(args, nav_file, config_dir, work):
    """Keep the hardware costmaps, speed limits and collision monitor with the reservation tree."""
    settings = yaml.safe_load(nav_file.read_text())
    # Use the same AMCL and reserved tree configuration as the existing Part 2 stack.
    template = yaml.safe_load((config_dir / 'nav2.yaml').read_text())
    settings.update(amcl=template['amcl'], twist_mux=template['twist_mux'])
    configure_traffic_navigation(settings, {'navigation': {'cruise_speed': .2}}, config_dir, work)
    del settings['twist_mux']  # The hardware agent gates the final collision-monitored Twist.

    base, odom = args['base_frame'], args['odom_frame']
    # Nav2 asks for reliable odometry. The agent republishes valid driver samples
    # on this private topic, including when a driver offers best-effort QoS.
    replace = {'robot1/base_footprint': base, 'robot1/odom': odom, '/robot1/odom': NAV_ODOM,
               '/robot1/scan': args['scan_topic'], '/robot1/cmd_vel': MONITORED}

    def measured(value):
        if isinstance(value, dict):
            return {key: measured(item) for key, item in value.items()}
        return replace.get(value, value) if isinstance(value, str) else value

    settings = measured(settings)
    params = {}
    for name, section in settings.items():
        params[name] = section.get(name, section)['ros__parameters']
        params[name]['use_sim_time'] = False
    # Seed once through the agent's SetInitialPose client with a nonzero covariance.
    params['amcl'].update(base_frame_id=base, odom_frame_id=odom, scan_topic=args['scan_topic'],
                          set_initial_pose=False)
    params['bt_navigator']['navigators'] = ['navigate_to_pose']
    params['behavior_server']['behavior_plugins'] = ['wait']
    params['planner_server']['GridBased']['tolerance'] = .025
    # Dopey's map can contain scans of the parked robots themselves. Use
    # the measured body polygon for self-clearing in Nav2's static layer.
    # The archived map, live obstacle layer and collision monitor stay intact.
    global_costmap = params['global_costmap']
    global_costmap.pop('robot_radius')
    global_costmap['footprint'] = params['local_costmap']['footprint']
    global_costmap['static_layer']['footprint_clearing_enabled'] = True
    controller = params['controller_server']
    # Part 1 tunes inflation for exploration with cost regulation disabled.
    # The reserved controller uses the full cost gradient for speed control.
    follow = controller['FollowPath']
    params['local_costmap']['inflation_layer'].update(
        inflation_radius=follow['cost_scaling_dist'], cost_scaling_factor=follow['inflation_cost_scaling_factor'])
    global_costmap['inflation_layer'].update(inflation_radius=.4, cost_scaling_factor=3.)
    controller['general_goal_checker'].update(xy_goal_tolerance=.04, yaw_goal_tolerance=.15)
    follow['rotate_to_heading_angular_vel'] = .6
    controller['ClearanceFollowPath']['max_vel_theta'] = .6
    params['velocity_smoother'].update(max_velocity=[.20, 0., .6], min_velocity=[-.15, 0., -.6],
                                       velocity_timeout=.25)
    params['collision_monitor'].update(cmd_vel_in_topic=SMOOTH, cmd_vel_out_topic=MONITORED)
    return settings


def launch_robot(context):
    """Start localization, reserved navigation and the disarmed local agent."""
    args = context.launch_configurations
    validate_hardware(args, context.environment.get('ROS_DOMAIN_ID'))
    share = Path(get_package_share_directory('edgeai_rescue'))
    description = Path(get_package_share_directory('edgeai_robot_description'))
    temporary = TemporaryDirectory(prefix='edgeai-part2-')
    work = Path(temporary.name)
    settings = hardware_parameters(args, description / 'config/part1_nav2_params.yaml', share / 'config', work)
    nav = work / 'nav2.yaml'
    nav.write_text(yaml.safe_dump(settings, sort_keys=False))
    clock = {'use_sim_time': False}
    specs = [
        ('amcl', 'amcl', []),
        ('controller', 'controller_server', [('cmd_vel', RAW)]),
        ('planner', 'planner_server', []),
        ('behaviors', 'behavior_server', [('cmd_vel', RAW)]),
        ('velocity_smoother', 'velocity_smoother', [('cmd_vel', RAW), ('cmd_vel_smoothed', SMOOTH)]),
        ('collision_monitor', 'collision_monitor', []),
        ('bt_navigator', 'bt_navigator', []),
    ]
    agent = {key: ParameterValue(args[key], value_type=str) for key in (
        'robot_id', 'run_id', 'map_revision', 'edge_ssh', 'map_yaml', 'odom_frame', 'base_frame',
        'odom_topic', 'cmd_vel_topic', 'scan_topic')}
    agent['bt_xml'] = settings['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml']
    return [
        RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup() or [])])),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[clock, {'yaml_filename': args['map_yaml'], 'topic_name': '/map', 'frame_id': 'map'}],
             on_exit=Shutdown(reason='Part 2 map server exited')),
        *[Node(package=f'nav2_{package}', executable=name, name=name, output='screen',
               parameters=[str(nav)], remappings=remappings, on_exit=Shutdown(reason=f'{name} exited'))
          for package, name, remappings in specs],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[clock, {'autostart': True, 'node_names': [
                 'map_server', *(name for _, name, _ in specs)]}],
             on_exit=Shutdown(reason='Part 2 lifecycle manager exited')),
        Node(package='edgeai_rescue', executable='part2_agent', name='part2_agent', output='screen',
             parameters=[clock, agent], on_exit=Shutdown(reason='Part 2 agent exited')),
    ]


def generate_launch_description():
    """Require the selected robot, verified run and driver frames."""
    return LaunchDescription([
        *[DeclareLaunchArgument(key) for key in (
            'robot_id', 'run_id', 'map_revision', 'map_yaml', 'edge_ssh', 'odom_frame', 'base_frame')],
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('scan_topic', default_value='/lidar/scan'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        OpaqueFunction(function=launch_robot),
    ])
