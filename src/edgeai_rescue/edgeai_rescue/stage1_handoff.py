"""Read and validate a frozen Stage 1 snapshot without a ROS installation."""

import argparse
import csv
from hashlib import sha256
import json
import math
from pathlib import Path

import yaml

from .edge_demo import load_reference_map
from .edge_fleet import validate_robot_id


MAP_KEYS = ('image', 'mode', 'resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh', 'frame_id')


def finite(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f'Expected a finite value, received {value!r}')
    return number


def read_rows(path, frame, revision, freeze, required_fields):
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        fields = reader.fieldnames or []
        if (len(fields) != len(set(fields)) or
                not {*required_fields, 'frame_id', 'map_revision', 'stamp_s'}.issubset(fields)):
            raise ValueError(f'{path.name} is missing required columns or has repeated columns')
        for row in reader:
            if row['frame_id'] != frame or row['map_revision'] != revision:
                raise ValueError(f'{path.name} references a different map frame or revision')
            if (row['stamp_s'] or row.get('status') != 'unavailable') and not 0 <= finite(row['stamp_s']) <= freeze:
                raise ValueError(f'{path.name} contains a timestamp outside Stage 1')
            yield row


def read_stage1(directory):
    map_path = directory / 'map.yaml'
    metadata = yaml.safe_load(map_path.read_text())
    frame, revision = metadata['frame_id'], metadata['map_revision']
    freeze = finite(metadata['freeze_time_s'])
    if not isinstance(frame, str) or not frame or metadata['image'] != 'map.pgm' or freeze < 0:
        raise ValueError('Invalid Stage 1 map metadata')
    map_keys = {key: metadata[key] for key in MAP_KEYS}
    organizer = metadata.get('organizer_transform')
    if organizer is not None:
        if not organizer['frame_id'] or len(organizer['pose']) != 3:
            raise ValueError('Invalid transform to the organizer frame')
        for value in organizer['pose']:
            finite(value)
        map_keys['organizer_transform'] = organizer
    image = (directory / 'map.pgm').read_bytes()
    calculated = sha256(image + yaml.safe_dump(map_keys, sort_keys=True).encode()).hexdigest()
    if calculated != revision:
        raise ValueError('The Stage 1 map revision does not match the frozen map')
    grid = load_reference_map(map_path)
    robots = {}
    for row in read_rows(directory / 'robots.csv', frame, revision, freeze, ('robot_id', 'x', 'y', 'yaw', 'status')):
        name, status = row['robot_id'], row['status']
        validate_robot_id(name)
        if name in robots or status not in ('localized', 'unlocalized', 'unavailable'):
            raise ValueError(f'Invalid or repeated robot {name!r}')
        pose = {axis: finite(row[axis]) for axis in ('x', 'y', 'yaw')} if status == 'localized' else None
        robots[name] = {'status': status, 'pose': pose, 'stamp_s': finite(row['stamp_s']) if row['stamp_s'] else None}
    if len(robots) != 4:
        raise ValueError('The competition handoff requires four distinct robots')
    targets, markers = {}, set()
    for row in read_rows(directory / 'targets.csv', frame, revision, freeze,
                         ('target_id', 'marker_id', 'type', 'x', 'y', 'robots_required')):
        name, marker, kind = row['target_id'], int(row['marker_id']), row['type']
        required = {'single_rescue': 1, 'cooperative_rescue': 2}.get(kind)
        if (not name or name in targets or marker < 0 or marker in markers
                or required is None or int(row['robots_required']) != required):
            raise ValueError(f'Invalid or repeated target {name!r}')
        markers.add(marker)
        targets[name] = {'id': marker, 'type': kind, 'center': [finite(row['x']), finite(row['y'])],
                         'robots_required': required, 'stamp_s': finite(row['stamp_s'])}
    return grid, {'frame_id': frame, 'map_revision': revision, 'freeze_time_s': freeze,
                  'organizer_transform': organizer, 'robots': robots, 'targets': targets}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--require-ready', action='store_true', help='Require all four robots to be localized')
    args = parser.parse_args(argv)
    try:
        grid, handoff = read_stage1(args.directory)
        missing = [robot for robot, item in handoff['robots'].items() if item['status'] != 'localized']
        if args.require_ready and missing:
            raise ValueError(f'Robots need localization before Stage 2: {", ".join(missing)}')
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.exit(1, f'Invalid Stage 1 handoff: {error}\n')
    print(json.dumps({**handoff, 'map_cells': list(grid.data.shape), 'stage2_pose_ready': not missing},
                     indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
