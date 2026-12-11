"""Launch the Part 2 arena, per-robot Nav2 stacks and rescue mission."""

from datetime import datetime, timezone
import math
from pathlib import Path
import shlex
import tempfile
import uuid
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import yaml

from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.geometry import shift_pose
from edgeai_rescue.launch_support import fleet_rviz, resolve_map, robot_parameters
from edgeai_rescue.robot_model import describe_robot, drive_center_x
from edgeai_rescue.scenarios import generate_scenario


def launch_part2(context, share, description_share):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    config_path = Path(value('config_file')).expanduser().resolve()
    mode = value('mission_mode')
    num_robots = int(value('num_robots') or (4 if mode == 'auto' else 2))
    config = load_mission_config(config_path, description_share, num_robots)
    if mode == 'auto':
        mode = 'fsm' if num_robots == 2 else 'fleet'
    if mode == 'fsm' and set(config['robots']) != {'robot1', 'robot2'}:
        raise ValueError('The fixed FSM requires robot1 and robot2. Use mission_mode:=auto for larger fleets.')
    if mode == 'fleet' and num_robots < 2:
        raise ValueError('The standard rescue mission needs two robots for C1.')
    temporary = tempfile.TemporaryDirectory(prefix='edgeai_part2_')
    temporary_path = Path(temporary.name)
    run_name = datetime.now(timezone.utc).strftime('run_%Y%m%dT%H%M%SZ_')+uuid.uuid4().hex[:6]
    evidence = Path(value('evidence_dir')).expanduser().resolve()/run_name
    evidence.mkdir(parents=True, exist_ok=True)
    common = {'use_sim_time': True}
    template = yaml.safe_load((share/'config/nav2.yaml').read_text())
    patience = float(config.get('traffic', {}).get('replan_patience_seconds', 8.0))
    if not math.isfinite(patience) or patience < 0.:
        raise ValueError('traffic.replan_patience_seconds must be finite and nonnegative')
    tree = ET.parse(share/'config/reserved_navigation.xml')
    tree.find('.//ReservedNavigation').set('replan_patience_seconds', str(patience))
    tree_path = temporary_path/'reserved_navigation.xml'
    tree.write(tree_path)
    template['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(tree_path)
    controller = template['controller_server']['ros__parameters']
    progress = controller['progress_checker']
    progress['movement_time_allowance'] = max(progress['movement_time_allowance'], patience)
    descriptions = {}
    for robot in config['robots']:
        descriptions[robot] = describe_robot(description_share/'urdf/edgeai_robot_real.urdf.xacro', robot)
    footprint = descriptions['robot1'][1]
    control_offset = drive_center_x(description_share/'urdf/edgeai_robot_real.urdf.xacro')
    world_path = description_share/'worlds/rescue_arena.sdf'
    map_path, image_override = value('map_yaml'), value('map_image')
    if value('scenario_seed'):
        scenario = evidence/'scenario'
        config = generate_scenario(int(value('scenario_seed')), config, description_share, footprint, scenario)
        config_path, world_path, map_path = scenario/'mission.yaml', scenario/'arena.sdf', scenario/'map.yaml'
        image_override = ''
    map_yaml = resolve_map(map_path, image_override, temporary_path/'map.yaml')
    (evidence/'map_metadata.yaml').write_text(Path(map_yaml).read_text())
    (evidence/'mission_config.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    flat_footprint = [float(coordinate) for point in footprint for coordinate in point]
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup() or [])])),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(description_share/'models')),
        # Manage the simulator PID directly so stopping a launch also stops physics.
        ExecuteProcess(cmd=['gz', 'sim', *shlex.split(value('gz_args')),
                            str(world_path), '--force-version', '8'],
                       name='gazebo', output='screen', on_exit=lambda event, ctx: [] if ctx.is_shutdown else [
                           Shutdown(reason=f'Gazebo exited with code {event.returncode}')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[common, {'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='map_lifecycle_manager',
             output='screen', parameters=[common, {'autostart': True, 'node_names': ['map_server']}]),
    ]
    for robot, start in config['robots'].items():
        description, _ = descriptions[robot]
        params_path = temporary_path/f'{robot}_nav2.yaml'
        params = robot_parameters(template, robot, start, footprint, control_offset, config)
        params_path.write_text(yaml.safe_dump(params, sort_keys=False))
        spawn = shift_pose([start['x'], start['y'], start['yaw']], control_offset)
        prefix = f'/{robot}'
        sensor_qos = {f'qos_overrides.{prefix}/scan.publisher.reliability': 'best_effort',
                      f'qos_overrides.{prefix}/scan.publisher.depth': 1,
                      f'qos_overrides.{prefix}/joint_states.publisher.reliability': 'best_effort'}
        actions.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
                 namespace=robot, output='screen', parameters=[common, {'robot_description': description,
                                                                     'frame_prefix': f'{robot}/'}]),
            Node(package='ros_gz_sim', executable='create', namespace=robot, output='screen',
                 arguments=['-name', robot, '-topic', f'{prefix}/robot_description', '-x', str(spawn[0]),
                            '-y', str(spawn[1]), '-z', '.01', '-Y', str(spawn[2])]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=robot, name='ros_gz_bridge',
                 output='screen', parameters=[sensor_qos], remappings=[(f'{prefix}/tf', '/tf')], arguments=[
                     f'{prefix}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                     f'{prefix}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                     f'{prefix}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                     f'{prefix}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                     f'{prefix}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                 ]),
            Node(package='twist_mux', executable='twist_mux', namespace=robot, name='twist_mux', output='screen',
                 parameters=[str(params_path)], remappings=[('cmd_vel_out', 'mux_cmd_vel')]),
        ])
        # Share libraries, DDS discovery and parameter files within each robot.
        # The isolated container gives each Nav2 component its own executor.
        servers = [
            ('amcl', 'nav2_amcl', 'nav2_amcl::AmclNode'),
            ('controller_server', 'nav2_controller', 'nav2_controller::ControllerServer'),
            ('planner_server', 'nav2_planner', 'nav2_planner::PlannerServer'),
            ('behavior_server', 'nav2_behaviors', 'behavior_server::BehaviorServer'),
            ('bt_navigator', 'nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator'),
            ('collision_monitor', 'nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor'),
        ]
        components = [ComposableNode(
            package=package, plugin=plugin, name=name, namespace=robot, parameters=[str(params_path)],
            remappings=[('cmd_vel', 'nav_cmd_vel')] if name in ('controller_server', 'behavior_server') else [],
        ) for name, package, plugin in servers]
        components.append(ComposableNode(
            package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
            name='navigation_lifecycle_manager', namespace=robot, parameters=[common, {
                'autostart': True, 'bond_timeout': 5., 'node_names': [name for name, _, _ in servers],
            }]))
        actions.append(ComposableNodeContainer(
            name='navigation_container', namespace=robot, package='rclcpp_components',
            executable='component_container_isolated', composable_node_descriptions=components,
            parameters=[str(params_path)], output='screen'))
    settings = [common, {
        'config_file': str(config_path),
        'evidence_dir': str(evidence),
        'num_robots': num_robots,
        'footprint': flat_footprint,
        'control_offset_x': control_offset,
    }]
    if mode == 'fsm':
        mission = [Node(package='edgeai_rescue', executable='mission', name='rescue_mission', output='screen',
                        parameters=settings+[
                            {'autostart_mission': value('autostart_mission').lower() == 'true',
                             'elapsed_before_part2': float(value('elapsed_before_part2')),
                             'initial_scan_angle': float(value('initial_scan_angle'))}])]
    else:
        executor = {'time_budget': float(value('time_budget'))} if value('time_budget') else {}
        if mode == 'fleet':
            remaining = config['timing']['combined_budget'] - float(value('elapsed_before_part2'))
            if remaining <= 0:
                raise ValueError('The combined mission time budget is exhausted.')
            executor.update(standard_mission=True, autostart_mission=value('autostart_mission') == 'true')
            executor.setdefault('time_budget', remaining)
        mission = [Node(package='edgeai_rescue', executable='task_executor', name='rescue_task_executor',
                        output='screen', parameters=[*settings, executor])]
        if mode == 'llm':
            llm = {'api_base': value('llm_api_base'), 'model': value('llm_model')}
            mission.append(Node(package='edgeai_rescue', executable='llm_planner', name='rescue_llm_planner',
                                output='screen', condition=IfCondition(LaunchConfiguration('enable_llm')),
                                parameters=[*settings, llm]))
    rviz_path = temporary_path/'fleet.rviz'
    if IfCondition(LaunchConfiguration('enable_rviz')).evaluate(context):
        fleet_rviz(share/'rviz/rescue_part2.rviz', rviz_path, config['robots'])
    actions.extend([
        Node(package='edgeai_rescue', executable='verifier', name='rescue_verifier',
             output='screen', parameters=settings),
        Node(package='edgeai_rescue', executable='peer_obstacles', name='rescue_peer_obstacles',
             output='screen', parameters=settings),
        Node(package='edgeai_rescue', executable='traffic', output='screen', parameters=settings),
        *mission,
        Node(package='rviz2', executable='rviz2', name='rescue_part2_rviz', output='screen', parameters=[common],
             condition=IfCondition(LaunchConfiguration('enable_rviz')),
             arguments=['-d', str(rviz_path)]),
    ])
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('edgeai_rescue'))
    description_share = Path(get_package_share_directory('edgeai_robot_description'))
    return LaunchDescription([
        DeclareLaunchArgument('scenario_seed', default_value='',
                              description='Generate a world, map, targets and start poses from an integer seed'),
        DeclareLaunchArgument('map_yaml', default_value=str(share/'maps/rescue_reference.yaml')),
        DeclareLaunchArgument('map_image', default_value='', description='Optional override for the map image path'),
        DeclareLaunchArgument('config_file', default_value=str(share/'config/mission.yaml')),
        DeclareLaunchArgument('evidence_dir', default_value='runs/part2'),
        DeclareLaunchArgument('autostart_mission', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mission_mode', default_value='auto', choices=['auto', 'fsm', 'llm'],
                              description='auto: standard S1/C1 rescue; fsm: fixed pair; llm: operator instruction'),
        DeclareLaunchArgument('num_robots', default_value='', choices=['', '1', '2', '3', '4'],
                              description='Default: four in auto, two in fsm and llm'),
        DeclareLaunchArgument('llm_api_base', default_value='http://localhost:8000/v1',
                              description='OpenAI-compatible endpoint of the LLM on the GPU edge node'),
        DeclareLaunchArgument('llm_model', default_value='',
                              description='Model name; empty selects the first served model'),
        DeclareLaunchArgument('enable_llm', default_value='true', choices=['true', 'false'],
                              description='false: publish plans on /rescue/mission_plan yourself'),
        DeclareLaunchArgument('time_budget', default_value='', description='Executor mission time limit, seconds'),
        DeclareLaunchArgument('elapsed_before_part2', default_value='0.0',
                              description='Seconds already used by Part 1 and transition'),
        DeclareLaunchArgument('initial_scan_angle', default_value='0.0',
                              description='Optional Nav2 collision-checked scan; maximum 0.5 rad'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('gz_args', default_value='-r -s'),
        DeclareLaunchArgument('gz_partition', default_value=f'edgeai_part2_{uuid.uuid4().hex}',
                              description='Gazebo transport partition for this run'),
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        OpaqueFunction(function=launch_part2, kwargs={'share': share, 'description_share': description_share}),
    ])
