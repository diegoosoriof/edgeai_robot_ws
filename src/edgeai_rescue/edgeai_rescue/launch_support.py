"""Build namespaced Nav2 parameters and validate the map-loading interface."""

from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from .geometry import shift_pose


def replace_robot(value, robot):
    if isinstance(value, dict):
        return {key: replace_robot(item, robot) for key, item in value.items()}
    if isinstance(value, list):
        return [replace_robot(item, robot) for item in value]
    return value.replace('{robot}', robot) if isinstance(value, str) else value


def configure_traffic_navigation(template, config, config_dir, temporary_path):
    overrides = yaml.safe_load((config_dir/'nav2_traffic.yaml').read_text())
    for node, section in overrides.items():
        template[node]['ros__parameters'].update(section['ros__parameters'])
    patience = float(config.get('traffic', {}).get('replan_patience_seconds', 8.))
    if not math.isfinite(patience) or patience < 0.:
        raise ValueError('traffic.replan_patience_seconds must be finite and nonnegative')
    tree = ET.parse(config_dir/'reserved_navigation.xml')
    tree.find('.//ReservedNavigation').set('replan_patience_seconds', str(patience))
    tree_path = temporary_path/'reserved_navigation.xml'
    tree.write(tree_path)
    template['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(tree_path)
    controller = template['controller_server']['ros__parameters']
    progress = controller['progress_checker']
    progress['movement_time_allowance'] = max(progress['movement_time_allowance'], patience)
    navigation = config.get('navigation', {})
    speed = float(navigation.get('cruise_speed', .45))
    if not math.isfinite(speed) or speed <= 0.:
        raise ValueError('navigation.cruise_speed must be finite and positive')
    controller['FollowPath']['desired_linear_vel'] = speed
    fallback = controller['ClearanceFollowPath']
    for limit in ('max_vel_x', 'max_speed_xy'):
        fallback[limit] = min(fallback[limit], speed)
    local = float(navigation.get('local_footprint_padding', .03))
    global_padding = float(navigation.get('global_footprint_padding', .05))
    if not (math.isfinite(local) and math.isfinite(global_padding) and .03 <= local <= global_padding):
        raise ValueError('Footprint padding must satisfy 0.03 <= local <= global and be finite')
    return local, global_padding


def costmap_parameters(robot, footprint, global_map, *, include_peers=True, padding=None):
    return {
        'use_sim_time': True, 'global_frame': 'map' if global_map else f'{robot}/odom',
        'robot_base_frame': f'{robot}/drive_frame',
        # Preserve planner access near the S1 stand.
        **({'robot_radius': .26} if global_map and padding is None else {'footprint': str(footprint)}),
        'footprint_padding': .01 if padding is None else padding,
        'resolution': .025, 'update_frequency': 3. if global_map else 8.,
        'publish_frequency': 2., 'transform_tolerance': .3,
        'rolling_window': not global_map, 'track_unknown_space': global_map,
        **({} if global_map else {'width': 3, 'height': 3}),
        'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
        'static_layer': {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                         'map_subscribe_transient_local': True},
        'obstacle_layer': {
            'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
            'observation_sources': 'scan peer' if include_peers else 'scan',
            'scan': {'topic': f'/{robot}/scan', 'data_type': 'LaserScan', 'clearing': True,
                     'marking': True, 'inf_is_valid': True, 'raytrace_max_range': 12.,
                     'obstacle_max_range': 12., 'obstacle_min_range': .0,
                     'max_obstacle_height': 1.0},
            'peer': {'topic': f'/{robot}/peer_obstacles', 'data_type': 'PointCloud2',
                     'sensor_frame': f'{robot}/base_footprint', 'clearing': True, 'marking': True,
                     'observation_persistence': 0., 'expected_update_rate': .5,
                     'min_obstacle_height': .0, 'max_obstacle_height': 1.,
                     'obstacle_max_range': 12., 'raytrace_max_range': 12.},
        },
        'inflation_layer': {'plugin': 'nav2_costmap_2d::InflationLayer',
                            'cost_scaling_factor': 3., 'inflation_radius': .40 if padding is None else .50},
        'always_send_full_costmap': True,
    }


def robot_parameters(template, robot, start, footprint, control_offset, *, include_peers=True, paddings=(None, None)):
    parameters = replace_robot(template, robot)
    amcl = parameters['amcl']['ros__parameters']
    initial = shift_pose([float(start['x']), float(start['y']), float(start['yaw'])], control_offset)
    amcl.update({'initial_pose': {'x': initial[0], 'y': initial[1], 'z': 0., 'yaw': initial[2]}})
    control_footprint = [[x-control_offset, y] for x, y in footprint]
    for name, global_map, padding in zip(('local_costmap', 'global_costmap'), (False, True), paddings):
        parameters[name] = {name: {'ros__parameters': costmap_parameters(
            robot, control_footprint, global_map, include_peers=include_peers, padding=padding)}}
    stop = [[x-control_offset+(.03 if x > 0 else -.03), y+(.03 if y > 0 else -.03)] for x, y in footprint]
    collision = parameters['collision_monitor']['ros__parameters']
    collision['StopFootprint']['points'] = str(stop)
    if not include_peers:
        collision['observation_sources'].remove('peer')
    return {robot: parameters}


def rviz_configuration(template, robots, *, traffic=False):
    """Use the saved RViz displays as templates for the active robot namespaces."""
    config = deepcopy(template)
    manager = config['Visualization Manager']
    shared, robot_displays = [], {'robot1': [], 'robot2': []}
    insertion = None
    for display in manager['Displays']:
        name = display['Name'].split(' ', 1)[0]
        if name in robot_displays:
            if insertion is None:
                insertion = len(shared)
            robot_displays[name].append(display)
        else:
            shared.append(display)

    displays = []
    colors = ('40; 150; 255', '255; 110; 25', '95; 210; 100', '210; 130; 255')
    for index, robot in enumerate(robots):
        source = 'robot1' if index % 2 == 0 else 'robot2'
        for display in robot_displays[source]:
            display = deepcopy(display)
            display['Name'] = robot + display['Name'][len(source):]
            if 'TF Prefix' in display:
                display['TF Prefix'] = robot
            for key in ('Topic', 'Description Topic'):
                if key in display:
                    display[key]['Value'] = f'/{robot}/' + display[key]['Value'].split('/', 2)[2]
            if 'Color' in display:
                display['Color'] = colors[index]
            displays.append(display)
    if insertion is not None:
        shared[insertion:insertion] = displays
    if traffic:
        for name, topic, enabled in (
            ('Traffic routes and right of way', '/rescue/traffic_markers', True),
            ('Traffic reservation rectangles', '/rescue/reservation_rectangles', False),
        ):
            shared.append({
                'Class': 'rviz_default_plugins/MarkerArray', 'Name': name, 'Enabled': enabled, 'Value': enabled,
                'Namespaces': {},
                'Topic': {'Value': topic, 'Depth': 1, 'Durability Policy': 'Transient Local',
                          'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable'},
            })
    manager['Displays'] = shared
    return config


def resolve_map(yaml_path, image_override, output):
    yaml_path = Path(yaml_path).expanduser().resolve()
    if not yaml_path.is_file():
        raise ValueError(f'Map YAML not found: {yaml_path}; supply map_yaml:=...')
    metadata = yaml.safe_load(yaml_path.read_text())
    image = Path(image_override).expanduser().resolve() if image_override else Path(metadata['image'])
    if not image.is_absolute():
        image = yaml_path.parent/image
    if not image.is_file():
        raise ValueError(f'Map image not found: {image}; supply map_image:=...')
    if float(metadata['resolution']) <= 0 or len(metadata['origin']) != 3:
        raise ValueError('Map requires positive resolution and an [x,y,yaw] origin')
    metadata['image'] = str(image)
    Path(output).write_text(yaml.safe_dump(metadata, sort_keys=False))
    return str(output)
