"""Seeded Part 2 assets must agree across physics, localization and mission verification."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from edgeai_rescue.configuration import load_mission_config
from edgeai_rescue.geometry import OccupancyGrid, Pose2D, polygon_at, polygons_overlap
from edgeai_rescue.reference_map import generate
from edgeai_rescue.robot_model import describe_robot
from edgeai_rescue.scenarios import generate_scenario

PACKAGE = Path(__file__).resolve().parents[1]
ARENA = PACKAGE.parent/'edgeai_robot_description'


def test_seed_replays_all_assets_and_aligns_targets_and_starts(tmp_path):
    base = load_mission_config(PACKAGE/'config/mission.yaml', ARENA, 4)
    _, body = describe_robot(ARENA/'urdf/edgeai_robot_real.urdf.xacro', 'robot1')
    maps, barriers, centers, starts = set(), set(), set(), set()
    for seed, folder in [(101, 'first'), (101, 'repeat'), (22, 'crossing'), (108, 'third')]:
        case = tmp_path/folder
        config = generate_scenario(seed, base, ARENA, body, case)
        world = ET.parse(case/'arena.sdf').getroot().find('world')
        data, meta = generate(case/'arena.sdf', ARENA/'models', tmp_path/'rebuilt')
        assert (case/'map.pgm').read_bytes() == (tmp_path/'rebuilt.pgm').read_bytes()
        assert yaml.safe_load((case/'mission.yaml').read_text()) == config
        grid = OccupancyGrid(data, meta['resolution'], meta['origin'])
        placed = []
        for start in config['robots'].values():
            pose = Pose2D(**start)
            assert grid.pose_is_free(pose, body, padding=.10)
            footprint = polygon_at(pose, body)
            assert not any(polygons_overlap(footprint, other) for other in placed)
            placed.append(footprint)
        assert len(placed) == 4
        for name, target in config['targets'].items():
            for element in (world.find(f"include[name='{name}']"), world.find(f"model[@name='{name}_zone']")):
                np.testing.assert_allclose(np.fromstring(element.findtext('pose'), sep=' ')[:2], target['center'])
            for slot in target['slots']:
                assert math.dist(target['center'], slot[:2]) < target['radius']
        s1 = polygon_at(Pose2D(*config['targets']['S1']['slots'][0]), body)
        assert not any(polygons_overlap(s1, polygon_at(Pose2D(*p), body), clearance=.04)
                       for p in config['targets']['C1']['staging'])
        maps.add((case/'map.pgm').read_bytes())
        barriers.add(tuple((m.findtext('pose'), m.findtext('link/collision/geometry/box/size'))
                           for m in world.findall('model') if m.get('name').startswith('obstacle_')))
        centers.add(tuple(tuple(t['center']) for t in config['targets'].values()))
        starts.add(tuple((r['x'], r['y'], r['yaw']) for r in config['robots'].values()))
    for name in ('arena.sdf', 'map.pgm', 'map.yaml', 'mission.yaml'):
        assert (tmp_path/'first'/name).read_bytes() == (tmp_path/'repeat'/name).read_bytes()
    assert len(maps) == len(barriers) == len(centers) == len(starts) == 3
    assert base['robots']['robot1']['x'] == .45
