import math

import numpy as np

from edgeai_aruco.global_scan import ScanMap


def scan(cells, resolution, pose):
    angles = np.linspace(-math.pi, math.pi, 90, endpoint=False)
    points = []
    for angle in angles:
        ranges = np.arange(.15, math.hypot(*cells.shape) * resolution, .015)
        direction = np.array([math.cos(pose[2] + angle), math.sin(pose[2] + angle)])
        indices = ((np.asarray(pose[:2]) + ranges[:, None] * direction) / resolution).astype(int)
        x, y = indices.T
        inside = (0 <= x) & (x < cells.shape[1]) & (0 <= y) & (y < cells.shape[0])
        indices = np.flatnonzero(cells[y[inside], x[inside]] == 100)
        if len(indices):
            points.append(ranges[indices[0]] * np.array([math.cos(angle), math.sin(angle)]))
    return np.array(points)


def arena():
    cells = np.zeros((80, 90), dtype=np.int8)
    cells[[0, -1], :] = 100
    cells[:, [0, -1]] = 100
    return cells


def test_scan_recovers_an_unknown_pose_with_asymmetric_geometry():
    cells = arena()
    cells[8:37, 17:20] = 100
    cells[51:54, 28:49] = 100
    cells[10:30, 66:70] = 100
    expected = (1.61, 2.82, -1.31)
    actual = ScanMap(cells, .05).locate(scan(cells, .05, expected), np.zeros(2))
    assert actual is not None
    assert math.hypot(actual[0] - expected[0], actual[1] - expected[1]) < .08
    assert abs(math.remainder(actual[2] - expected[2], math.tau)) < .07


def test_scan_rejects_pose_aliases_in_a_symmetric_arena():
    cells = arena()
    points = scan(cells, .05, (1.61, 2.82, -.71))
    assert ScanMap(cells, .05).locate(points, np.zeros(2)) is None


def test_scan_rejects_an_alias_whose_clear_rays_cross_a_wall():
    room = np.zeros((54, 52), dtype=np.int8)
    room[[0, -1], :] = 100
    room[:, [0, -1]] = 100
    room[31:36, 32:40] = 100
    room[13:17, 38:45] = 100
    expected = (1.15, 1.15, .59)
    hits = scan(room, .05, expected)

    cells = np.full((54, 109), 100, dtype=np.int8)
    cells[:, :52] = room
    cells[:, 57:] = room
    cells[31, 66:87] = 100

    actual = ScanMap(cells, .05).locate(hits, np.zeros(2))
    assert actual is not None
    assert math.hypot(actual[0] - expected[0], actual[1] - expected[1]) < .08
    assert abs(math.remainder(actual[2] - expected[2], math.tau)) < .07
