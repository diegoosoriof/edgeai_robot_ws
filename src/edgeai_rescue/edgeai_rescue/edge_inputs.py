"""Map loading and robot identity checks shared by the standalone and simulation paths."""

import re

import numpy as np

import yaml

from .geometry import OccupancyGrid


def validate_robot_id(robot):
    """Validate a robot identifier shared by the snapshot reader and simulation fleet."""
    if not isinstance(robot, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]{0,127}', robot):
        raise ValueError(f'Invalid robot ID: {robot!r}')
    return robot


def load_reference_map(map_path):
    """Load the trinary PGM fixture without a ROS map server."""
    metadata = yaml.safe_load(map_path.read_text())
    image = (map_path.parent / metadata['image']).read_bytes()
    # Read the 8-bit binary PGM format emitted by the reference map generator.
    header = re.match(rb'P5\n([1-9][0-9]*) ([1-9][0-9]*)\n255\n', image)
    if header is None or metadata.get('mode') != 'trinary':
        raise ValueError('Expected the generated binary PGM and trinary map metadata')
    width, height = map(int, header.groups())
    pixels = np.frombuffer(image, dtype=np.uint8, offset=header.end()).reshape(height, width)
    shades = pixels[::-1] / 255.  # Image starts at the top row, map at the bottom.
    occupancy = shades if metadata['negate'] else 1. - shades
    cells = np.full((height, width), -1, dtype=np.int8)
    cells[occupancy < metadata['free_thresh']] = 0
    cells[occupancy > metadata['occupied_thresh']] = 100
    return OccupancyGrid(cells, metadata['resolution'], metadata['origin'])
