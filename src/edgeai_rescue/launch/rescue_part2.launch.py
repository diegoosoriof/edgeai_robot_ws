"""Part 2: Gazebo, shared map, independent AMCL/Nav2, verification and FSM."""

from datetime import datetime, timezone
from pathlib import Path
import tempfile
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from edgeai_rescue.launch_support import configure_traffic_navigation, resolve_map, robot_parameters, rviz_configuration
from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.edge_fleet import read_profile, resolve_fleet
from edgeai_rescue.edge_wire import DEFAULT_PORT, development_port
from edgeai_rescue.geometry import shift_pose
from edgeai_rescue.robot_model import describe_robot, drive_center_x


def launch_part2(context, share, description_share):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    mode = value('mission_mode')
    num_robots = int(value('num_robots') or (4 if mode == 'fleet' else 2))
    config_default = 'traffic_row_mission.yaml' if mode == 'fleet' else 'mission.yaml'
    config_path = Path(value('config_file') or share/'config'/config_default).expanduser().resolve()
    traffic_setting = value('enable_traffic')
    traffic = traffic_setting == 'true' or (traffic_setting == 'auto' and mode == 'fleet')
    profile_path = value('fleet_profile')
    edge_mode = mode in ('edge', 'edge_bridge')
    if traffic and mode not in ('edge_bridge', 'fleet', 'llm'):
        raise ValueError('enable_traffic requires edge_bridge, fleet, or llm mode')
    if mode == 'fleet' and num_robots < 2:
        raise ValueError('The standard rescue mission needs two robots for C1')
    if mode == 'edge' and num_robots != 1:
        raise ValueError('Use one robot for same-process Edge, or use mission_mode:=edge_bridge')
    if profile_path and mode != 'edge_bridge':
        raise ValueError('fleet_profile requires mission_mode:=edge_bridge')
    single_edge = edge_mode and num_robots == 1
    config = load_mission_config(config_path, description_share, None if single_edge or profile_path else num_robots)
    domains = {}
    telemetry_endpoint = None
    if profile_path:
        profile = read_profile(Path(profile_path).expanduser())
        entries = profile.entries
        telemetry_endpoint = profile.telemetry_endpoint
        config['robots'], endpoints = resolve_fleet(config, entries)
        if len(endpoints) != num_robots:
            raise ValueError('num_robots must match the enabled fleet profile count')
        domains = {robot: domain for robot, _, enabled, domain in entries if enabled and domain is not None}
    if mode == 'fsm' and set(config['robots']) != {'robot1', 'robot2'}:
        raise ValueError('The hardcoded FSM requires exactly robot1 and robot2; use mission_mode:=llm')
    if single_edge and not profile_path:
        robot = value('edge_robot')
        if robot not in config['robots']:
            raise ValueError(f'Edge demo robot {robot!r} has no configured arena start pose')
        config['robots'] = {robot: config['robots'][robot]}
    if mode == 'edge_bridge' and not profile_path:
        base_port = development_port(value('bridge_port'))
        endpoints = {robot: (value('bridge_host'), development_port(base_port + index))
                     for index, robot in enumerate(config['robots'])}
    fixture_port = value('organizer_odom_fixture_port')
    if fixture_port:
        if mode != 'edge_bridge':
            raise ValueError('organizer_odom_fixture_port requires mission_mode:=edge_bridge')
        fixture_port = development_port(fixture_port)
        if fixture_port in {port for _, port in endpoints.values()} or (
                telemetry_endpoint is not None and fixture_port == telemetry_endpoint[1]):
            raise ValueError('Organizer odometry fixture port must be separate from team transport endpoints')
    leader = next(iter(config['robots']))
    environments = {robot: {'ROS_DOMAIN_ID': str(domains[robot])} if domains else {} for robot in config['robots']}
    temporary = tempfile.TemporaryDirectory(prefix='edgeai_part2_')
    temporary_path = Path(temporary.name)
    map_yaml = resolve_map(value('map_yaml'), value('map_image'), temporary_path/'map.yaml')
    run_name = datetime.now(timezone.utc).strftime('run_%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:6]
    evidence = Path(value('evidence_dir')).expanduser().resolve()/run_name
    evidence.mkdir(parents=True, exist_ok=True)
    (evidence/'map_metadata.yaml').write_text(Path(map_yaml).read_text())
    resolved_config = evidence/'mission_config.yaml'
    resolved_config.write_text(yaml.safe_dump(config, sort_keys=False))
    if edge_mode:
        config_path = resolved_config
    common = {'use_sim_time': True}
    template = yaml.safe_load((share/'config/nav2.yaml').read_text())
    paddings = (configure_traffic_navigation(template, config, share/'config', temporary_path)
                if traffic else (None, None))
    descriptions = {}
    for robot in config['robots']:
        descriptions[robot] = describe_robot(description_share/'urdf/edgeai_robot_real.urdf.xacro', robot)
    footprint = next(iter(descriptions.values()))[1]
    control_offset = drive_center_x(description_share/'urdf/edgeai_robot_real.urdf.xacro')
    flat_footprint = [float(coordinate) for point in footprint for coordinate in point]
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup() or [])])),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(description_share/'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),
            launch_arguments={'gz_args': value('gz_args')+' '+str(description_share/'worlds/rescue_arena.sdf'),
                              'on_exit_shutdown': 'true'}.items()),
    ]
    for env in (environments.values() if domains else [{}]):
        actions.extend([
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
                 additional_env=env, arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 additional_env=env, parameters=[common, {'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map'}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='map_lifecycle_manager',
                 output='screen', additional_env=env, parameters=[common, {'autostart': True, 'node_names': ['map_server']}]),
        ])
    for robot, start in config['robots'].items():
        env = environments[robot]
        description, _ = descriptions[robot]
        params_path = temporary_path/f'{robot}_nav2.yaml'
        params = robot_parameters(template, robot, start, footprint, control_offset, include_peers=not single_edge,
                                  paddings=paddings)
        if config['localization'].get('initialization') == 'global':
            amcl = params[robot]['amcl']['ros__parameters']
            amcl.pop('initial_pose', None)
            actions.append(Node(
                package='edgeai_aruco', executable='scan_initializer', namespace=robot,
                output='screen', additional_env=env,
                parameters=[common, {'base_frame': f'{robot}/drive_frame'}]))
        params_path.write_text(yaml.safe_dump(params, sort_keys=False))
        spawn = shift_pose([start['x'], start['y'], start['yaw']], control_offset)
        prefix = f'/{robot}'
        sensor_qos = {f'qos_overrides.{prefix}/scan.publisher.reliability': 'best_effort',
                      f'qos_overrides.{prefix}/scan.publisher.depth': 1,
                      f'qos_overrides.{prefix}/joint_states.publisher.reliability': 'best_effort'}
        actions.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
                 namespace=robot, output='screen', additional_env=env, parameters=[common, {'robot_description': description,
                                                                     'frame_prefix': f'{robot}/'}]),
            Node(package='ros_gz_sim', executable='create', namespace=robot, output='screen',
                 additional_env=env,
                 arguments=['-name', robot, '-topic', f'{prefix}/robot_description', '-x', str(spawn[0]),
                            '-y', str(spawn[1]), '-z', '.01', '-Y', str(spawn[2])]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=robot, name='ros_gz_bridge',
                 output='screen', additional_env=env, parameters=[sensor_qos], remappings=[(f'{prefix}/tf', '/tf')], arguments=[
                     f'{prefix}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                     f'{prefix}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                     f'{prefix}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                     f'{prefix}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                     f'{prefix}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 ]),
            Node(package='twist_mux', executable='twist_mux', namespace=robot, name='twist_mux', output='screen',
                 additional_env=env, parameters=[str(params_path)], remappings=[('cmd_vel_out', 'mux_cmd_vel')]),
        ])
        for package, executable, name in (
            ('nav2_amcl', 'amcl', 'amcl'),
            ('nav2_controller', 'controller_server', 'controller_server'),
            ('nav2_planner', 'planner_server', 'planner_server'),
            ('nav2_behaviors', 'behavior_server', 'behavior_server'),
            ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
            ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        ):
            actions.append(Node(package=package, executable=executable, namespace=robot, name=name,
                                output='screen', additional_env=env, parameters=[str(params_path)],
                                remappings=[('cmd_vel', 'nav_cmd_vel')] if name in ('controller_server', 'behavior_server') else []))
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', namespace=robot,
            name='navigation_lifecycle_manager', output='screen', additional_env=env, parameters=[common, {
                'autostart': True, 'bond_timeout': 5.,
                'node_names': ['amcl', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator', 'collision_monitor'],
            }]))
    settings = [common, {'config_file': str(config_path), 'evidence_dir': str(evidence), 'num_robots': num_robots,
                         'footprint': flat_footprint, 'control_offset_x': control_offset}]
    traffic_settings = {'enable_traffic': traffic}
    if mode == 'fsm':
        mission = [Node(package='edgeai_rescue', executable='mission', name='rescue_mission', output='screen',
                        parameters=settings+[
                            {'autostart_mission': value('autostart_mission').lower() == 'true',
                             'elapsed_before_part2': float(value('elapsed_before_part2')),
                             'initial_scan_angle': float(value('initial_scan_angle'))}])]
    elif mode == 'edge':
        mission = [Node(package='edgeai_rescue', executable='gazebo_edge', name='rescue_gazebo_edge', output='screen',
                        parameters=settings+[
                            {'autostart_mission': value('autostart_mission').lower() == 'true'}])]
    elif mode == 'edge_bridge':
        mission = [
            Node(package='edgeai_rescue', executable='gazebo_bridge',
                 name='rescue_gazebo_bridge' if single_edge else f'rescue_gazebo_bridge_{robot}',
                 output='screen', additional_env=environments[robot], parameters=settings+[{
                     'robot_name': robot, 'bridge_host': endpoints[robot][0], 'bridge_port': endpoints[robot][1],
                     'telemetry_port': telemetry_endpoint[1] if telemetry_endpoint is not None else 0,
                     'organizer_odom_fixture_port': fixture_port or 0,
                     'publish_fleet_progress': robot == leader,
                     **traffic_settings,
                 }])
            for robot in config['robots']
        ]
    else:
        executor = dict(traffic_settings)
        if value('time_budget'):
            executor['time_budget'] = float(value('time_budget'))
        if mode == 'fleet':
            remaining = config['timing']['combined_budget'] - float(value('elapsed_before_part2'))
            if remaining <= 0.:
                raise ValueError('The combined mission time budget is exhausted')
            executor.setdefault('time_budget', remaining)
            executor.update(standard_mission=True, autostart_mission=value('autostart_mission') == 'true')
        mission = [
            Node(package='edgeai_rescue', executable='task_executor', name='rescue_task_executor',
                 output='screen', parameters=settings+[executor]),
        ]
        if mode == 'llm':
            mission.append(Node(package='edgeai_rescue', executable='llm_planner', name='rescue_llm_planner', output='screen',
                 condition=IfCondition(LaunchConfiguration('enable_llm')),
                 parameters=settings+[{
                     'api_base': value('llm_api_base'), 'model': value('llm_model'),
                     'temperature': float(value('llm_temperature')),
                     'max_tokens': int(value('llm_max_tokens')),
                     'timeout': float(value('llm_request_timeout')),
                     'overall_timeout': float(value('llm_overall_timeout')),
                     'max_attempts': int(value('llm_max_attempts')),
                     'max_response_bytes': int(value('llm_max_response_bytes')),
                     'json_mode': value('llm_json_mode').lower() == 'true',
                 }]))
    rviz_path = share/'rviz/rescue_part2.rviz'
    if value('enable_rviz').lower() == 'true':
        rviz = rviz_configuration(yaml.safe_load(rviz_path.read_text()), [leader] if domains else config['robots'],
                                  traffic=traffic)
        rviz_path = temporary_path/'rescue_part2.rviz'
        rviz_path.write_text(yaml.safe_dump(rviz, sort_keys=False))
    if domains:
        monitoring = [Node(package='edgeai_rescue', executable='simulation_monitor', name='rescue_verifier',
                           output='screen', additional_env=environments[leader],
                           parameters=settings+[{'robot_domains': list(domains.values()), **traffic_settings}])]
        monitoring += [
            Node(package='edgeai_rescue', executable='peer_obstacles', name=f'rescue_peer_obstacles_{robot}',
                 output='screen', additional_env=environments[robot], parameters=settings+[{'robot_name': robot}])
            for robot in config['robots']
        ]
    else:
        monitoring = [
            Node(package='edgeai_rescue', executable='verifier', name='rescue_verifier', output='screen', parameters=settings),
            Node(package='edgeai_rescue', executable='peer_obstacles', name='rescue_peer_obstacles', output='screen', parameters=settings),
        ]
        if traffic:
            monitoring.append(Node(package='edgeai_rescue', executable='traffic', name='rescue_traffic',
                                   output='screen', parameters=settings))
    actions.extend([
        *monitoring,
        *mission,
        Node(package='rviz2', executable='rviz2', name='rescue_part2_rviz', output='screen', parameters=[common],
             additional_env=environments[leader],
             condition=IfCondition(LaunchConfiguration('enable_rviz')),
             arguments=['-d', str(rviz_path)]),
    ])
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('edgeai_rescue'))
    description_share = Path(get_package_share_directory('edgeai_robot_description'))
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', default_value=str(share/'maps/rescue_reference.yaml')),
        DeclareLaunchArgument('map_image', default_value='', description='Optional override for the map image path'),
        DeclareLaunchArgument('config_file', default_value='', description='Mission config override'),
        DeclareLaunchArgument('evidence_dir', default_value='runs/part2'),
        DeclareLaunchArgument('autostart_mission', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mission_mode', default_value='fsm', choices=['fsm', 'fleet', 'llm', 'edge', 'edge_bridge'],
                              description='fsm, fleet S1/C1, llm, same-process edge, or standalone edge_bridge'),
        DeclareLaunchArgument('enable_traffic', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Enable Nav2 path reservations. Auto enables traffic in fleet mode'),
        DeclareLaunchArgument('num_robots', default_value='', choices=['', '1', '2', '3', '4'],
                              description='Robots to spawn. Defaults to four in fleet mode and two elsewhere'),
        DeclareLaunchArgument('edge_robot', default_value='robot2',
                              description='One configured arena robot for the standalone S1 demonstration'),
        DeclareLaunchArgument('bridge_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('bridge_port', default_value=str(DEFAULT_PORT)),
        DeclareLaunchArgument('fleet_profile', default_value='',
                              description='Optional edge_bridge fleet profile for endpoints and independent ROS domains'),
        DeclareLaunchArgument('organizer_odom_fixture_port', default_value='',
                              description='Optional local POST /odom fixture on an unreserved port'),
        DeclareLaunchArgument('llm_api_base', default_value='http://127.0.0.1:8000/v1',
                              description='OpenAI-compatible endpoint of the LLM on the GPU edge node'),
        DeclareLaunchArgument('llm_model', default_value='', description='Model name; empty selects the first served model'),
        DeclareLaunchArgument('llm_temperature', default_value='0.0'),
        DeclareLaunchArgument('llm_max_tokens', default_value='1024'),
        DeclareLaunchArgument('llm_request_timeout', default_value='120.0',
                              description='Maximum time per local inference request in seconds'),
        DeclareLaunchArgument('llm_overall_timeout', default_value='180.0',
                              description='Total local inference deadline in seconds'),
        DeclareLaunchArgument('llm_max_attempts', default_value='3'),
        DeclareLaunchArgument('llm_max_response_bytes', default_value='1000000'),
        DeclareLaunchArgument('llm_json_mode', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('enable_llm', default_value='true', choices=['true', 'false'],
                              description='false: publish plans on /rescue/mission_plan yourself'),
        DeclareLaunchArgument('time_budget', default_value='', description='Executor mission time limit, seconds'),
        DeclareLaunchArgument('elapsed_before_part2', default_value='0.0', description='Seconds already used by Part 1 and transition'),
        DeclareLaunchArgument('initial_scan_angle', default_value='0.0', description='Optional Nav2 collision-checked scan; maximum 0.5 rad'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r'),
        DeclareLaunchArgument('gz_partition', default_value=f'edgeai_part2_{uuid.uuid4().hex}',
                              description='Gazebo transport partition for this run'),
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        OpaqueFunction(function=launch_part2, kwargs={'share': share, 'description_share': description_share}),
    ])
