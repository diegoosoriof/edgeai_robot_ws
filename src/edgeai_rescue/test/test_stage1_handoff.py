from nav_msgs.msg import OccupancyGrid
import pytest

from edgeai_aruco.stage1_export import export_stage1
from edgeai_rescue.stage1_handoff import read_stage1


def test_read_frozen_stage1_bundle_and_reject_mismatched_map(tmp_path):
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.width, grid.info.height, grid.info.resolution = 3, 2, .05
    grid.info.origin.orientation.w = 1.
    grid.data = [0, -1, 100, 100, 0, -1]
    directory = tmp_path / 'submission'
    targets = [{'target_id': 'C4', 'marker_id': 10, 'type': 'cooperative_rescue', 'x': .1, 'y': .1,
                'robots_required': 2, 'stamp_s': 10.}]
    robots = [{'robot_id': f'robot{index}', 'x': .1, 'y': .1, 'yaw': -1., 'status': 'localized', 'stamp_s': 20.}
              for index in range(1, 4)]
    robots.append({'robot_id': 'robot4', 'x': '', 'y': '', 'yaw': '', 'status': 'unavailable', 'stamp_s': ''})
    assert export_stage1(directory, grid, 20., targets, robots) == directory
    assert {path.name for path in directory.iterdir()} == {'map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'}
    loaded_grid, snapshot = read_stage1(directory)
    assert loaded_grid.data.tolist() == [[0, -1, 100], [100, 0, -1]]
    assert snapshot['targets']['C4']['robots_required'] == 2
    assert snapshot['robots']['robot4']['pose'] is None
    image = directory / 'map.pgm'
    original = {path.name: path.read_bytes() for path in directory.iterdir()}
    assert export_stage1(directory, grid, 21., [], []) == directory
    assert {path.name: path.read_bytes() for path in directory.iterdir()} == original
    before = original[image.name]
    image.write_bytes(before[:-1] + bytes([before[-1] ^ 1]))
    with pytest.raises(ValueError, match='revision'):
        read_stage1(directory)
