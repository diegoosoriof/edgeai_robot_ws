"""Write a frozen Stage 1 map, target estimates and fleet poses."""

import csv
from hashlib import sha256
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import yaml


TARGET_FIELDS = ('target_id', 'marker_id', 'type', 'x', 'y', 'robots_required', 'stamp_s',
                 'frame_id', 'map_revision')
ROBOT_FIELDS = ('robot_id', 'x', 'y', 'yaw', 'status', 'stamp_s', 'frame_id', 'map_revision')


def export_stage1(directory, grid, freeze_time, targets, robots, *, organizer_transform=None):
    """Publish all four files together. Repeated requests keep the first snapshot."""
    directory = Path(directory)
    if directory.is_dir():
        return directory
    info = grid.info
    width, height = info.width, info.height
    origin = info.origin
    rotation = origin.orientation
    origin_yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                            1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    origin_xy_yaw = [origin.position.x, origin.position.y, origin_yaw]
    if (not grid.header.frame_id or min(width, height) <= 0 or len(grid.data) != width * height
            or not math.isfinite(info.resolution) or info.resolution <= 0
            or not all(math.isfinite(value) for value in origin_xy_yaw)):
        raise ValueError('The shared occupancy grid is invalid')
    cells = np.asarray(grid.data, dtype=np.int16).reshape(height, width)
    pixels = np.full(cells.shape, 205, dtype=np.uint8)
    pixels[(0 <= cells) & (cells < 20)] = 254
    pixels[cells >= 65] = 0
    image = f'P5\n{width} {height}\n255\n'.encode() + pixels[::-1].tobytes()
    metadata = {'image': 'map.pgm', 'mode': 'trinary', 'resolution': info.resolution,
                'origin': origin_xy_yaw, 'negate': 0, 'occupied_thresh': .65, 'free_thresh': .196,
                'frame_id': grid.header.frame_id}
    if organizer_transform is not None:
        metadata['organizer_transform'] = organizer_transform
    revision = sha256(image + yaml.safe_dump(metadata, sort_keys=True).encode()).hexdigest()
    shared = {'frame_id': grid.header.frame_id, 'map_revision': revision}
    metadata.update(shared, freeze_time_s=freeze_time)
    with TemporaryDirectory(prefix='.stage1-', dir=directory.parent) as temp:
        bundle = Path(temp) / 'submission'
        bundle.mkdir()
        (bundle / 'map.pgm').write_bytes(image)
        (bundle / 'map.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
        for filename, fields, rows in (
            ('targets.csv', TARGET_FIELDS, targets),
            ('robots.csv', ROBOT_FIELDS, robots),
        ):
            with (bundle / filename).open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                writer.writeheader()
                writer.writerows({**row, **shared} for row in rows)
        bundle.rename(directory)
    return directory
