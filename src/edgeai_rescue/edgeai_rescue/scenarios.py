"""Generate repeatable four-robot rescue arenas from the shared Gazebo assets."""

from copy import deepcopy
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import yaml

from .geometry import OccupancyGrid, Pose2D, polygon_at, polygons_overlap, staging_poses, target_slots, validate_goals
from .reference_map import generate
from .scheduler import TravelModel


def set_pose(model, x, y, z, angle):
    model.find('pose').text = f'{x:.6f} {y:.6f} {z} 0 0 {angle:.9f}'


def place_targets(world, config, footprint, rng, seed):
    # Place the stands on distinct sides, with the approach lanes facing inwards.
    lanes = []
    for name, side in zip(('S1', 'C1'), rng.sample(range(4), 2)):
        angle = side * math.pi/2
        nx, ny = math.cos(angle), math.sin(angle)
        target = config['targets'][name]
        offsets = [0.] if name == 'S1' else [-.39, .39]
        for _ in range(100):
            depth, lateral = rng.uniform(1.7, 1.95), rng.uniform(-.88, .88)
            x, y = round(2.5-depth*nx-lateral*ny, 3), round(2.5-depth*ny+lateral*nx, 3)

            def approach(forward, sideways):
                return [round(x+forward*nx-sideways*ny, 3), round(y+forward*ny+sideways*nx, 3),
                        math.atan2(-ny, -nx)]

            slots = [approach(.42, offset) for offset in offsets]
            staging = [approach(target['radius']+.34, offset) for offset in offsets]
            # C1 robots can be staged while S1 is occupied.
            if name == 'C1':
                waiting_at_s1 = polygon_at(Pose2D(*config['targets']['S1']['slots'][0]), footprint)
                if any(polygons_overlap(waiting_at_s1, polygon_at(Pose2D(*pose), footprint), clearance=.04)
                       for pose in staging):
                    continue
            break
        else:
            raise ValueError(f'Seed {seed}: no separated staging lanes')

        set_pose(world.find(f"include[name='{name}']"), x, y, 0, angle+math.pi/2)
        zone = world.find(f"model[@name='{name}_zone']")
        set_pose(zone, x, y, .001, 0.)
        zone.find('.//cylinder/radius').text = str(target['radius'])
        target['center'] = [x, y]
        target['goals'] = dict(zip(target['robots'], slots, strict=True))
        target['slots'], target['staging'] = slots, staging
        lanes.extend([[x, y], *slots, *target['staging']])
    return lanes


def place_obstacles(world, box_template, lanes, rng, seed):
    obstacles = []
    desired = rng.randint(2, 4)
    for _ in range(500):
        x, y = rng.uniform(.95, 4.05), rng.uniform(.95, 4.05)
        width, length = rng.uniform(.18, .45), rng.uniform(.55, 1.35)
        radius = math.hypot(width, length)/2
        if any(math.dist((x, y), pose[:2]) < radius+.53 for pose in lanes):
            continue
        if any(math.hypot(x-ox, y-oy) < radius+r+.5 for ox, oy, r in obstacles):
            continue
        obstacles.append((x, y, radius))
        model = deepcopy(box_template)
        model.set('name', f'obstacle_{len(obstacles)}')
        set_pose(model, x, y, .25, rng.uniform(-math.pi, math.pi))
        for size in model.findall('.//box/size'):
            size.text = f'{width:.4f} {length:.4f} 0.5'
        world.append(model)
        if len(obstacles) == desired:
            break
    if len(obstacles) < 2:
        raise ValueError(f'Seed {seed}: insufficient space for interior obstacles')


def generate_scenario(seed, config, arena_share, footprint, output):
    """Write a matched world, occupancy map and mission under a new run directory."""
    rng = random.Random(seed)
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    tree = ET.parse(arena_share/'worlds/rescue_arena.sdf')
    world = tree.getroot().find('world')
    box_template = world.find("model[@name='O2']")
    for name in ('W1', 'W1b', 'W2', 'O2', 'O3', 'start_area'):
        world.remove(world.find(f"model[@name='{name}']"))

    config = deepcopy(config)
    config.pop('additional_robots', None)
    if set(config['targets']) != {'S1', 'C1'}:
        raise ValueError('Seeded scenarios use the S1 and C1 rescue targets')
    lanes = place_targets(world, config, footprint, rng, seed)
    place_obstacles(world, box_template, lanes, rng, seed)

    world_path = output/'arena.sdf'
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    data, metadata = generate(world_path, arena_share/'models', output/'map')
    grid = OccupancyGrid(data, metadata['resolution'], metadata['origin'])
    travel = TravelModel(grid, inflation=.26)
    anchor = config['targets']['S1']['slots'][0]
    for target in config['targets'].values():
        validate_goals(target, grid, footprint)
        for pose in target_slots(target) + staging_poses(target):
            if not grid.pose_is_free(Pose2D(*pose), footprint, padding=.03) or not travel.reachable(pose, anchor):
                raise ValueError(f'Seed {seed}: unreachable rescue or staging pose {pose}')

    starts = []
    for name in config['robots']:
        for _ in range(2000):
            x, y = (round(rng.uniform(.52, 4.48), 3) for _ in range(2))
            pose = Pose2D(x, y, round(rng.uniform(-math.pi, math.pi), 6))
            if any(math.dist((x, y), p[:2]) < .79 for p in lanes) or any(
                    math.dist((x, y), p) < .85 for p in starts):
                continue
            if grid.pose_is_free(pose, footprint, padding=.10) and travel.reachable((x, y), anchor):
                starts.append((x, y))
                config['robots'][name] = {'x': x, 'y': y, 'yaw': pose.yaw}
                break
        else:
            raise ValueError(f'Seed {seed}: could not place {name}')
    config['scenario_seed'] = seed
    (output/'mission.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    return config
