"""Build namespaced Nav2 parameters and validate the map-loading interface."""

from copy import deepcopy
import math
from pathlib import Path

import yaml

from .geometry import shift_pose


def replace_robot(value, robot):
    if isinstance(value, dict):
        return {key: replace_robot(item, robot) for key, item in value.items()}
    if isinstance(value, list):
        return [replace_robot(item, robot) for item in value]
    return value.replace('{robot}', robot) if isinstance(value, str) else value


def fleet_rviz(template_path, output_path, robots):
    """Expand robot displays only for the namespaces in this launch."""
    config = yaml.safe_load(template_path.read_text())
    manager = config['Visualization Manager']
    displays = []
    colors = ('40; 150; 255', '255; 110; 25', '95; 210; 125', '200; 125; 245')
    for display in manager['Displays']:
        if '{robot}' in display['Name']:
            for robot, color in zip(robots, colors):
                item = replace_robot(display, robot)
                if item.get('Color') == '{color}':
                    item['Color'] = color
                displays.append(item)
        else:
            displays.append(display)
    manager['Displays'] = displays
    output_path.write_text(yaml.safe_dump(config, sort_keys=False))


STOP_PADDING = .03
COSTMAP_RESOLUTION = .025
LOCAL_FOOTPRINT_PADDING = .04
GLOBAL_FOOTPRINT_PADDING = .05


def footprint_paddings(config):
    """Total metres added to the URDF footprint on each side in each Nav2 costmap."""
    settings = config.get('navigation', {})
    local = float(settings.get('local_footprint_padding', LOCAL_FOOTPRINT_PADDING))
    global_padding = float(settings.get('global_footprint_padding', GLOBAL_FOOTPRINT_PADDING))
    if not (math.isfinite(local) and math.isfinite(global_padding) and STOP_PADDING <= local <= global_padding):
        raise ValueError(f'Footprint padding must be finite and satisfy {STOP_PADDING} <= local <= global')
    return local, global_padding


def costmap_parameters(robot, footprint, global_map, padding=None):
    if padding is None:
        padding = GLOBAL_FOOTPRINT_PADDING if global_map else LOCAL_FOOTPRINT_PADDING
    return {
        'use_sim_time': True, 'global_frame': 'map' if global_map else f'{robot}/odom',
        'robot_base_frame': f'{robot}/drive_frame',
        # Keep both planning envelopes outside the independent 3 cm stop
        # boundary. Costmap cell size is not a physical footprint margin.
        'footprint': str(footprint),
        'footprint_padding': padding,
        'resolution': COSTMAP_RESOLUTION, 'update_frequency': 3. if global_map else 8.,
        'publish_frequency': 2., 'transform_tolerance': .3,
        'rolling_window': not global_map, 'track_unknown_space': global_map,
        **({} if global_map else {'width': 3, 'height': 3}),
        'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
        'static_layer': {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                         'map_subscribe_transient_local': True},
        'obstacle_layer': {
            'plugin': 'nav2_costmap_2d::ObstacleLayer', 'enabled': True,
            'observation_sources': 'scan peer',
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
                            'cost_scaling_factor': 3., 'inflation_radius': .50},
        'always_send_full_costmap': True,
    }


def robot_parameters(template, robot, start, footprint, control_offset, config=None):
    """Apply the mission's per-fleet tuning and resolve one robot namespace."""
    config = config or {}
    parameters = replace_robot(deepcopy(template), robot)
    amcl = parameters['amcl']['ros__parameters']
    initial = shift_pose([float(start['x']), float(start['y']), float(start['yaw'])], control_offset)
    amcl.update({'initial_pose': {'x': initial[0], 'y': initial[1], 'z': 0., 'yaw': initial[2]}})
    navigation = config.get('navigation', {})
    if 'cruise_speed' in navigation:
        speed = float(navigation['cruise_speed'])
        if not math.isfinite(speed) or speed <= 0.:
            raise ValueError('navigation.cruise_speed must be finite and positive')
        controller = parameters['controller_server']['ros__parameters']
        controller['FollowPath']['desired_linear_vel'] = speed
        fallback = controller['ClearanceFollowPath']
        for limit in ('max_vel_x', 'max_speed_xy'):
            fallback[limit] = min(fallback[limit], speed)
    local_padding, global_padding = footprint_paddings(config)
    control_footprint = [[x-control_offset, y] for x, y in footprint]
    costmaps = (('local_costmap', False, local_padding), ('global_costmap', True, global_padding))
    for name, global_map, padding in costmaps:
        settings = costmap_parameters(robot, control_footprint, global_map, padding)
        parameters[name] = {name: {'ros__parameters': settings}}
    stop = [
        [x - control_offset + (STOP_PADDING if x > 0 else -STOP_PADDING),
         y + (STOP_PADDING if y > 0 else -STOP_PADDING)]
        for x, y in footprint
    ]
    parameters['collision_monitor']['ros__parameters']['StopFootprint']['points'] = str(stop)
    return {robot: parameters}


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
