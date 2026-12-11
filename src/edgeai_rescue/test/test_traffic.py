"""Reservation geometry, traffic policy, and deterministic crossing tests."""
import math

import numpy as np
import pytest

from edgeai_rescue.geometry import Pose2D, polygon_at, polygons_overlap

from edgeai_rescue.traffic import Reservations, corridor, corridors_overlap

BODY = [[-.20, -.14], [.20, -.14], [.20, .14], [-.20, .14]]


def row(start, end):
    return corridor([start, end], start, .6)


def test_clip_from_current_pose_around_bend_with_duplicate_waypoints():
    points = corridor([(0, 0), (1, 0), (1, 0), (1, 5)], (.8, 0), .5)
    assert np.allclose(points[0], [.8, 0])
    assert np.allclose(points[-1], [1, .3])
    np.testing.assert_allclose(points[1], [1., 0.])
    assert np.all((points[:, 1] == 0) | (points[:, 0] == 1))
    assert np.allclose(row((0, 0), (.02, 0))[-1], [.02, 0])
    assert np.allclose(row((0, 0), (0, 0)), [[0, 0]])
    assert np.allclose(row((0, 0), (.205, 0)), [[0., 0.], [.205, 0]])


def test_distant_crossing_and_parallel_routes():
    a = row((0, 0), (12, 0))
    policy = Reservations('ab', {}, BODY, 0.)
    claim = policy.path_rectangles(a, 0.)
    assert not corridors_overlap(claim, policy.path_rectangles(row((10, -1), (10, 1)), math.pi/2))
    assert not corridors_overlap(claim, policy.path_rectangles(row((0, .6), (12, .6)), 0.))


def setup_crossing(order):
    policy = Reservations(order, {'priority_order': order}, BODY, 0.)
    poses = {'a': [-.40, 0., 0.], 'b': [0., -.40, math.pi/2]}
    rows = {'a': row(poses['a'][:2], (1, 0)), 'b': row(poses['b'][:2], (0, 1))}
    return policy, poses, rows


@pytest.mark.parametrize('order', [('a', 'b'), ('b', 'a')])
def test_ranks_release_after_three_updates_and_parked_body(order):
    policy = Reservations(order, {}, BODY, 0.)
    poses = {'a': [-.65, 0., 0.], 'b': [0., -.65, math.pi/2]}
    rows = {'a': row(poses['a'][:2], (1, 0)), 'b': row(poses['b'][:2], (0, 1))}
    winner, waiter = order
    decisions = policy.update(0., rows, poses, lambda *_: False)
    assert decisions[winner].state == 'moving'
    assert decisions[waiter].blocker == winner
    rows.pop(winner)
    poses[winner] = [2., 2., 0.]
    for t, state in ((.1, 'clearing'), (.2, 'clearing'), (.3, 'moving')):
        assert policy.update(t, rows, poses, lambda *_: False)[waiter].state == state
    poses[winner] = [*rows[waiter][-1], 0.]
    assert policy.update(.4, rows, poses, lambda *_: False)[waiter].state == 'blocked'
    assert not corridors_overlap(policy.rectangles[waiter], [polygon_at(Pose2D(*poses[winner]), BODY)])


def test_stall_swaps_once_only_with_clearance_and_restores_order():
    policy, poses, rows = setup_crossing(('a', 'b'))
    poses['b'][1] = -.46  # Only the reservations touch, so use the normal cooldown.
    rows['b'] = row(poses['b'][:2], (0., 1.))
    poses['a'][0] = -.64  # Winner has stalled short of the other robot's footprint.
    rows['a'] = row(poses['a'][:2], (1., 0.))
    policy.update(1., rows, poses, lambda *_: True, dict.fromkeys(poses, 10.))
    policy.update(3.9, rows, poses, lambda *_: True, dict.fromkeys(poses, 10.))
    d = policy.update(4., rows, poses, lambda *_: False, dict.fromkeys(poses, 10.))
    assert not policy.swaps and d['a'].state == 'moving' and d['b'].state == 'yielding'
    for t in (4.1, 4.2, 4.3, 10., 20.):
        d = policy.update(t, rows, poses, lambda *_: True, dict.fromkeys(poses, 10.))
        assert policy.swaps == [('a', 'b')]
    assert d['b'].state == 'moving' and policy.ranks == ['b', 'a']
    rows.pop('b')
    policy.update(21., rows, poses, lambda *_: True, dict.fromkeys(poses, 10.))
    assert not policy.swaps and policy.ranks == ['a', 'b']


def test_head_on_no_space_no_swap():
    policy, poses, rows = setup_crossing(('a', 'b'))
    poses = {'a': [0., 0., 0.], 'b': [.48, 0., math.pi]}
    rows = {'a': row((0, 0), (2, 0)), 'b': row((.48, 0), (-1, 0))}
    for t in (1., 5., 30.):
        d = policy.update(t, rows, poses, lambda *_: True, dict.fromkeys(poses, t))
        assert all(decision.waiting for decision in d.values()) and not policy.swaps


def test_four_robots_finish_two_independent_crossings_with_clearance():
    policy = Reservations('abcd', {}, BODY, 0.)
    starts = np.array([[-.65, 0.], [0., -.65], [2.35, 0.], [3., -.65]])
    ends = starts + [[1.45, 0.], [0., 1.45], [1.45, 0.], [0., 1.45]]
    xy = starts.copy()
    waits = set()
    for tick in range(130):
        poses = {r: [*pos, (i % 2)*math.pi/2] for i, (r, pos) in enumerate(zip('abcd', xy))}
        rows = {r: row(p, e) for r, p, e in zip('abcd', xy, ends) if np.linalg.norm(e-p) > .001}
        d = policy.update(tick*.1, rows, poses, lambda *_: False)
        for i, r in enumerate('abcd'):
            if d[r].state == 'moving':
                delta = ends[i] - xy[i]
                xy[i] += delta * min(1., .05/np.linalg.norm(delta))
            elif d[r].state == 'yielding':
                waits.add(r)
        for i in range(4):
            for j in range(i):
                assert not polygons_overlap(polygon_at(Pose2D(*xy[i], (i % 2)*math.pi/2), BODY),
                                            polygon_at(Pose2D(*xy[j], (j % 2)*math.pi/2), BODY), clearance=.02)
        if not rows:
            break
    assert waits == {'b', 'd'} and np.allclose(xy, ends)


def test_lower_rank_robot_in_front_can_clear_lane_after_swap():
    policy = Reservations(['rear', 'front'], {'rear_margin': .02}, BODY, 0.)
    poses = {'rear': [0., 0., 0.], 'front': [.49, 0., 0.]}
    rows = {r: row(p[:2], (3., 0.)) for r, p in poses.items()}
    for t in (0., .1, .2):
        d = policy.update(t, rows, poses, lambda *_: True, dict.fromkeys(poses, t))
        assert d['rear'].state == 'blocked' and d['front'].state == 'yielding'
    for t in (.35, .45, .55):
        d = policy.update(t, rows, poses, lambda *_: True, dict.fromkeys(poses, t))
    assert d['front'].state == 'moving' and d['rear'].waiting


def test_repeated_timestamp_does_not_count_as_three_clear_observations():
    policy, poses, rows = setup_crossing(('a', 'b'))
    policy.update(0., rows, poses, lambda *_: False)
    rows.pop('a')
    poses['a'] = [2., 2., 0.]
    for _ in range(10):
        assert policy.update(.1, rows, poses, lambda *_: False)['b'].state == 'clearing'
    policy.reset()
    assert not policy.decisions and not policy.swaps and not policy.watch


def test_dense_and_sparse_plans_generate_the_same_chain():
    dense = np.column_stack((np.linspace(0., 1., 1001), np.zeros(1001)))
    policy = Reservations('a', {}, BODY, 0.)
    dense_boxes = policy.path_rectangles(corridor(dense, (0., 0.), .6), 0.)
    np.testing.assert_allclose(dense_boxes, policy.path_rectangles(row((0., 0.), (1., 0.)), 0.))


def test_promotion_checks_live_costmap_and_rejects_stale_data():
    from types import SimpleNamespace
    from edgeai_rescue.traffic_node import TrafficNode

    from nav_msgs.msg import OccupancyGrid as GridMessage
    msg = GridMessage()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 5
    msg.info.width = msg.info.height = 40
    msg.info.resolution = .05
    msg.info.origin.orientation.w = 1.
    msg.data = [0]*1600
    fixture = SimpleNamespace(maps={}, last_tick=5.)
    TrafficNode.on_map(fixture, 'a', msg)
    _, grid = fixture.maps['a']
    box = np.array([[.4, .45], [1.1, .45], [1.1, .55], [.4, .55]])
    assert TrafficNode.swap_clear(fixture, 'a', [box])
    grid.data[12, 14] = 100  # Beside the narrow rectangle.
    assert TrafficNode.swap_clear(fixture, 'a', [box])
    grid.data[10, 14] = 99  # A footprint edge can touch the inflation band.
    assert TrafficNode.swap_clear(fixture, 'a', [box])
    grid.data[10, 14] = 0
    grid.data[8, 14] = 100  # Touches the lower edge at the costmap resolution.
    assert not TrafficNode.swap_clear(fixture, 'a', [box])
    grid.data[8, 14] = 0
    for cell in (-1, 100):
        grid.data[10, 14] = cell
        assert not TrafficNode.swap_clear(fixture, 'a', [box])
    grid.data[:] = 0
    assert not TrafficNode.swap_clear(fixture, 'a', [box - [1., 0.]])
    fixture.last_tick += 2.
    assert not TrafficNode.swap_clear(fixture, 'a', [box])


def test_chain_matches_configured_robot_dimensions_and_includes_both_ends():
    from pathlib import Path
    import yaml
    from edgeai_rescue.robot_model import describe_robot, drive_center_x

    package = Path(__file__).resolve().parents[1]
    tuning = yaml.safe_load((package/'config/mission.yaml').read_text())['traffic']
    model = package.parent/'edgeai_robot_description/urdf/edgeai_robot_real.urdf.xacro'
    _, body = describe_robot(model, 'robot1')
    offset = drive_center_x(model)
    policy = Reservations(['robot1'], tuning, body, offset)
    straight = corridor([(0, 0), (policy.horizon, 0)], (0, 0), policy.horizon)
    boxes = np.asarray(policy.path_rectangles(straight, 0.))
    intervals = math.ceil(policy.horizon/policy.spacing - 1e-9)
    assert boxes.shape == (intervals+1, 4, 2)
    length, width = np.ptp(body, axis=0)
    np.testing.assert_allclose(np.ptp(boxes[:, :, 0], axis=1), length+tuning['front_margin']+tuning['rear_margin'])
    np.testing.assert_allclose(np.ptp(boxes[:, :, 1], axis=1), width+2*tuning['footprint_margin'])
    np.testing.assert_allclose(boxes[:, 0, 0], np.min(body, axis=0)[0]-offset-tuning['rear_margin']
                               + np.linspace(0., policy.horizon, intervals+1))
    for a, b in zip(boxes[:-1], boxes[1:]):
        assert polygons_overlap(a, b)


def test_chain_uses_measured_heading_then_path_tangents_with_independent_margins():
    policy = Reservations('a', {'spacing': .15, 'footprint_margin': .01,
                                'front_margin': .03, 'rear_margin': .02}, BODY, .08)
    path = [(0., 0.), (.30, 0.), (.30, .30)]
    boxes = policy.path_rectangles(corridor(path, path[0], .6), math.pi/4)
    expected = [(0., 0., math.pi/4), (.15, 0., 0.), (.30, 0., math.pi/2),
                (.30, .15, math.pi/2), (.30, .30, math.pi/2)]
    envelope = [[-.30, -.15], [.15, -.15], [.15, .15], [-.30, .15]]
    assert len(boxes) == len(expected)
    for box, pose in zip(boxes, expected):
        np.testing.assert_allclose(box, polygon_at(Pose2D(*pose), envelope), atol=1e-12)
    stopped, = policy.path_rectangles(np.array([path[0]]), math.pi)
    np.testing.assert_allclose(stopped, polygon_at(Pose2D(0., 0., math.pi), envelope), atol=1e-12)


def test_coarse_spacing_still_overlaps_and_clips_at_short_goal():
    policy = Reservations('a', {'spacing': 1.0}, BODY, .08)
    boxes = policy.path_rectangles(row((0., 0.), (2., 0.)), math.pi)
    assert len(boxes) > 2
    assert all(polygons_overlap(a, b) for a, b in zip(boxes[:-1], boxes[1:]))
    short = policy.path_rectangles(row((0., 0.), (.035, 0.)), 0.)
    assert len(short) == 2
    np.testing.assert_allclose(short[-1], policy.envelope + [.035, 0.])


@pytest.mark.parametrize('param', ['footprint_margin', 'front_margin', 'rear_margin', 'spacing'])
def test_invalid_dimensions_are_rejected(param):
    with pytest.raises(ValueError):
        Reservations('a', {param: -.01}, BODY, 0.)


def test_debug_rectangles_match_the_claims_around_a_bend_and_clear_stale_markers():
    from types import SimpleNamespace
    from visualization_msgs.msg import Marker
    from edgeai_rescue.traffic_node import TrafficNode

    policy, poses, rows = setup_crossing(('a', 'b'))
    rows['a'] = corridor([poses['a'][:2], [-.12, 0.], [-.12, 1.]], poses['a'][:2], .6)
    poses['b'][1] = -.65
    rows['b'] = row(poses['b'][:2], (0., 1.))
    decisions = policy.update(0., rows, poses, lambda *_: False)
    assert len(policy.rectangles['a']) == 4
    messages = []
    node = SimpleNamespace(policy=policy, region_counts={}, regions=SimpleNamespace(publish=messages.append))
    states = {name: {'state': d.state} for name, d in decisions.items()}
    TrafficNode.draw_rectangles(node, poses, states)
    for name in rows:
        outlines = [m for m in messages[-1].markers if m.ns == name]
        assert [m.id for m in outlines] == list(range(len(policy.rectangles[name])))
        for marker, box in zip(outlines, policy.rectangles[name]):
            assert marker.action == Marker.ADD and marker.type == Marker.LINE_STRIP and marker.header.frame_id == 'map'
            assert len(marker.points) == 5 and marker.points[0] == marker.points[-1]
            np.testing.assert_allclose([(p.x, p.y) for p in marker.points[:-1]], box)
    published_ids = {(m.ns, m.id) for m in messages[-1].markers if m.ns in rows and m.action == Marker.ADD}
    policy.update(.1, {}, poses, lambda *_: False)
    TrafficNode.draw_rectangles(node, poses, {n: {'state': 'parked'} for n in poses})
    assert {(m.ns, m.id) for m in messages[-1].markers if m.ns in rows and m.action == Marker.DELETE} == published_ids


def test_far_reservation_conflict_stops_before_entering_and_holds_until_clear():
    policy = Reservations(['a', 'b'], {'footprint_margin': .02}, BODY, 0.)
    poses = {'a': [-.65, 0., 0.], 'b': [0., -.65, math.pi/2]}
    rows = {r: row(p[:2], end) for (r, p), end in zip(poses.items(), [(3., 0.), (0., 3.)])}
    assert policy.update(0., {'b': rows['b']}, poses, lambda *_: False)['b'].state == 'moving'
    decisions = policy.update(.1, rows, poses, lambda *_: False)
    assert decisions['a'].state == 'moving'
    assert decisions['b'].state == 'yielding' and decisions['b'].blocker == 'a'
    assert not corridors_overlap(policy.rectangles['a'], policy.rectangles['b'])
    requested = policy.path_rectangles(rows['b'], poses['b'][2])
    assert corridors_overlap(requested, policy.rectangles['a'])
    assert not corridors_overlap(requested[:2], policy.rectangles['a'])
    assert policy.update(.2, rows, poses, lambda *_: False)['b'].state == 'yielding'
    poses['a'] = [1., 0., 0.]
    rows['a'] = row(poses['a'][:2], (3., 0.))
    for t, state in ((.3, 'clearing'), (.4, 'clearing'), (.5, 'moving')):
        assert policy.update(t, rows, poses, lambda *_: False)['b'].state == state


def test_parallel_traffic_yields_only_when_the_rectangles_overlap():
    policy = Reservations('ab', {'footprint_margin': .08}, BODY, 0.)
    for angle in (0., .7, math.pi/2):
        forward = np.array([math.cos(angle), math.sin(angle)])
        sideways = np.array([-forward[1], forward[0]])
        for gap, expected in ((.37, 'yielding'), (.45, 'moving')):
            policy.reset()
            poses = {'a': [0., 0., angle], 'b': [*(gap*sideways), angle]}
            rows = {r: row(p[:2], p[:2]+forward) for r, p in poses.items()}
            decisions = policy.update(1., rows, poses, lambda *_: False)
            assert not corridors_overlap(policy.rectangles['a'], policy.rectangles['b'])
            assert decisions['a'].state == 'moving' and decisions['b'].state == expected

def test_close_crossing_with_small_padding_brakes_for_both_moving_bodies():
    policy = Reservations('ab', {'lookahead': 1., 'spacing': .125, 'footprint_margin': .02,
                                 'front_margin': .02, 'rear_margin': .01}, BODY, .0875)
    xy = np.array([[-.7, 0.], [0., -.7]])
    goals = np.array([[1.1, 0.], [0., 1.1]])
    for tick in range(90):
        poses = {r: (*p, j*math.pi/2) for j, (r, p) in enumerate(zip('ab', xy))}
        rows = {r: corridor([p, end], p, policy.horizon) for r, p, end in zip('ab', xy, goals)
                if math.dist(p, end) > 1e-8}
        decisions = policy.update(.1*tick, rows, poses, lambda *_: True)
        for j, r in enumerate('ab'):
            if decisions[r].state == 'moving':
                xy[j, j] = min(goals[j, j], xy[j, j]+.06)
        assert not polygons_overlap(polygon_at(Pose2D(*xy[0], 0.), policy.body),
                                    polygon_at(Pose2D(*xy[1], math.pi/2), policy.body))
    np.testing.assert_allclose(xy, goals)


def test_swap_cannot_release_a_car_with_a_body_at_the_far_end_of_its_corridor():
    policy = Reservations(['rear', 'front', 'parked'], {'lookahead': 1., 'spacing': .125,
                          'footprint_margin': .02, 'swap_lookahead': .20}, BODY, 0.)
    poses = {'rear': [0., 0., 0.], 'front': [.48, 0., 0.], 'parked': [1.50, 0., 0.]}
    rows = {r: corridor([poses[r][:2], (3., 0.)], poses[r][:2], 1.) for r in ('rear', 'front')}
    checks = []

    def step_clear(name, boxes):
        checks.append(name)
        return all(box[:, 0].max() < 1. for box in boxes)

    for t in (0., 3., 3.1, 3.2):
        decisions = policy.update(t, rows, poses, step_clear, dict.fromkeys(poses, 10.))
    assert not policy.swaps and decisions['front'].waiting
    assert decisions['rear'].state == 'blocked'
    poses['parked'] = [2., 2., 0.]
    for t in (3.3, 3.4, 3.5):
        decisions = policy.update(t, rows, poses, step_clear, dict.fromkeys(poses, 10.))
    assert checks and set(checks) == {'front'}
    assert policy.swaps == [('rear', 'front')] and decisions['front'].state == 'moving'


def test_start_row_stall_with_inflated_cells_releases_robot2():
    """Replay the axle poses and bends at the observed robot1/robot2 standstill."""
    from types import SimpleNamespace
    from nav_msgs.msg import OccupancyGrid as GridMessage
    from edgeai_rescue.traffic_node import TrafficNode

    poses = {'robot1': [.429, .749, 1.278], 'robot2': [1.129, .812, 1.116],
             'robot3': [1.743, .549, 1.575]}
    paths = {'robot1': [(.429, .749), (.507, .880), (.651, 1.059), (.852, 1.132), (1.094, 1.146)],
             'robot2': [(1.129, .812), (1.253, .989), (1.444, 1.082), (1.682, 1.111), (1.941, 1.08)]}
    rows = {r: corridor(path, poses[r][:2], 1.) for r, path in paths.items()}
    policy = Reservations(poses, {'footprint_margin': .02, 'rear_margin': .01, 'lookahead': 1.,
                                  'spacing': .125, 'swap_lookahead': .20},
                          [[-.23, -.17], [.20, -.17], [.20, .17], [-.23, .17]], .0875)
    msg = GridMessage()
    msg.header.frame_id, msg.header.stamp.sec = 'map', 4
    msg.info.width = msg.info.height = 100
    msg.info.resolution = .025
    msg.info.origin.orientation.w = 1.
    msg.data = [0]*10000
    msg.data[30*100+43] = 99  # Inflation inside the sampled footprint at standstill.
    node = SimpleNamespace(maps={}, last_tick=4.)
    TrafficNode.on_map(node, 'robot2', msg)

    def clear(name, boxes):
        return TrafficNode.swap_clear(node, name, boxes)

    assert policy.update(1., rows, poses, clear, dict.fromkeys(poses, 10.))['robot2'].state == 'yielding'
    for t in (4., 4.1, 4.2):
        decisions = policy.update(t, rows, poses, clear, dict.fromkeys(poses, 10.))
    assert policy.swaps == [('robot1', 'robot2')]
    assert decisions['robot2'].state == 'moving'


def test_four_metre_reservations_end_before_first_conflict_and_do_not_shadow_third_car():
    policy = Reservations('abc', {'lookahead': 4., 'spacing': .125, 'footprint_margin': .02}, BODY, 0.)
    poses = {'a': [1.5, -1., math.pi/2], 'b': [0., 0., 0.], 'c': [3., -1., math.pi/2]}
    goals = {'a': (1.5, 3.), 'b': (4., 0.), 'c': (3., 3.)}
    rows = {r: corridor([p[:2], goals[r]], p[:2], 4.) for r, p in poses.items()}
    wanted = {r: policy.path_rectangles(row, poses[r][2]) for r, row in rows.items()}
    decisions = policy.update(0., rows, poses, lambda *_: False)
    grants = policy.rectangles
    assert decisions['a'].state == decisions['c'].state == 'moving'
    assert decisions['b'].state == 'yielding' and decisions['b'].blocker == 'a'
    first_bad = next(i for i, box in enumerate(wanted['b']) if corridors_overlap([box], grants['a']))
    assert 1 < first_bad < len(wanted['b'])-1
    np.testing.assert_allclose(grants['b'], wanted['b'][:first_bad])
    assert not corridors_overlap(grants['a'], grants['b'])
    assert corridors_overlap(wanted['b'][first_bad+1:], wanted['c'])
    np.testing.assert_allclose(grants['c'], wanted['c'])
    assert policy.granted_rows['b'][-1, 0] == pytest.approx((first_bad-1)*policy.spacing)
    policy.update(.1, {'b': rows['b']}, poses, lambda *_: False)
    np.testing.assert_allclose(policy.rectangles['b'], wanted['b'])


def test_body_swap_needs_two_fresh_standstills_and_does_not_restore_during_motion():
    policy = Reservations(['rear', 'front'], {'stall_seconds': 3., 'body_swap_seconds': .3}, BODY, 0.)
    poses = {'rear': [0., 0., 0.], 'front': [.48, 0., 0.]}
    rows = {r: row(p[:2], (3., 0.)) for r, p in poses.items()}
    for t, quiet in [(0., {}), (5., {'rear': -1., 'front': 5.}), (10., {'rear': 5., 'front': -1.}),
                     (11., {'rear': .15, 'front': 1.})]:
        policy.update(t, rows, poses, lambda *_: True, quiet)
        assert not policy.swaps
    policy.update(11.2, rows, poses, lambda *_: True, {'rear': .35, 'front': 1.2})
    assert policy.swaps == [('rear', 'front')]
    poses['front'] = [2., 2., 0.]
    rows['front'] = row((2., 2.), (3., 2.))
    policy.update(12., rows, poses, lambda *_: True, {'rear': .6, 'front': -1.})
    assert policy.ranks == ['front', 'rear']
    policy.update(14., rows, poses, lambda *_: True, {'rear': .6, 'front': .6})
    assert policy.ranks == ['rear', 'front']


def test_odometry_standstill_rejects_rotation_creep_stale_and_reset_samples():
    from edgeai_rescue.traffic import Standstill
    motion = Standstill()
    for t in (1., 1.1, 1.2, 1.3, 1.4):
        motion.observe(t, (0., 0., 0.), 0., 0.)
    assert motion.duration(1.41) == pytest.approx(.4)
    assert motion.duration(2.) < 0
    motion.observe(2., (0., 0., 0.), 0., 0.)
    assert motion.duration(2.) == 0.
    motion.observe(2.1, (0., 0., .05), 0., -.2)
    assert motion.duration(2.1) < 0
    motion.observe(2.2, (.0, .1, .05), .02, 0.)
    assert motion.duration(2.2) < 0
    motion.observe(2.3, (.0, .1, .05), 0., 0.)
    motion.observe(2.4, (.0, .12, .05), 0., 0.)  # pose changed even with a zero twist
    assert motion.duration(2.4) == 0.
    motion.observe(.2, (.0, .12, .05), 0., 0.)
    assert motion.duration(.2) == 0.


def test_third_robot_cannot_interrupt_an_exchange_while_the_original_paths_still_conflict():
    policy = Reservations('abc', {'lookahead': 1., 'spacing': .125, 'body_swap_seconds': .3}, BODY, 0.)
    policy.ranks, policy.swaps = list('bac'), [('a', 'b')]
    poses = {'a': [1.1, -.9, math.pi/2], 'b': [0., 0., 0.], 'c': [.48, 0., 0.]}
    policy.exchange_origins[('a', 'b')] = polygon_at(Pose2D(*poses['b']), policy.body)
    rows = {r: corridor([p[:2], end], p[:2], 1.) for (r, p), end in zip(poses.items(), [(1.1, 1.), (2., 0.), (2., 0.)])}
    quiet = dict.fromkeys(poses, 5.)
    for t in (0., 1.):
        policy.update(t, rows, poses, lambda *_: True, quiet)
        assert policy.swaps == [('a', 'b')]
    poses['a'] = [1.1, 2., math.pi/2]
    rows['a'] = row((1.1, 2.), (1.1, 3.))
    quiet['a'] = -1.
    policy.update(2., rows, poses, lambda *_: True, quiet)
    assert policy.swaps == [('b', 'c')] and policy.ranks == list('cab')
    policy.update(3., {}, poses, lambda *_: True, dict.fromkeys(poses, 1.))
    assert not policy.swaps and policy.ranks == list('abc')

def test_following_teammate_does_not_lock_a_new_crossing_after_first_handoff():
    policy = Reservations('abc', {'lookahead': 1., 'spacing': .125, 'body_swap_seconds': .3}, BODY, 0.)
    # b has already travelled a metre since its promotion over a. a's future
    # path still overlaps b's; c is directly ahead now and can pull clear.
    policy.ranks, policy.swaps = list('bac'), [('a', 'b')]
    policy.exchange_origins[('a', 'b')] = polygon_at(Pose2D(-1., 0., 0.), policy.body)
    poses = {'a': [-.65, 0., 0.], 'b': [0., 0., 0.], 'c': [.48, 0., 0.]}
    rows = {r: corridor([p[:2], (3., 0.)], p[:2], 1.) for r, p in poses.items()}
    for t in (0., .4):
        policy.update(t, rows, poses, lambda *_: True, {'a': -1., 'b': t, 'c': t})
    assert policy.swaps == [('b', 'c')] and policy.ranks == list('cab')


def test_reverse_reservations_follow_the_axle_and_keep_the_caster_on_its_actual_side():
    from edgeai_rescue.traffic import DirectedPath
    policy = Reservations('a', {'spacing': .10, 'footprint_margin': .02}, BODY, .08)
    route = DirectedPath([(0., 0.), (.4, 0.), (.4, 0.), (0., 0.)], [0., 0., 0., 0.])
    assert route.first_pose_index == 0
    # Pass a gear change, then revisit the same x coordinates travelling tail-first.
    for x in (0., .18, .38, .4):
        route.clip((x, 0.), .20)
    row, reverse = route.clip((.3, 0.), .20)
    assert route.first_pose_index == 2  # Original waypoint, after the duplicate cusp.
    np.testing.assert_allclose(row, [[.3, 0.], [.1, 0.]])
    assert reverse.all()
    boxes = policy.path_rectangles(row, 0., reverse)
    np.testing.assert_allclose(boxes[-1], policy.envelope + [.1, 0.], atol=1e-12)
