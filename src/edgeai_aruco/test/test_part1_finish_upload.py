"""Recorder finish, export and retry sequencing without a ROS graph."""

import json
from concurrent.futures import Future
from types import SimpleNamespace

from edgeai_aruco.part1_record import Part1Recorder
from edgeai_aruco.stage1_upload import upload_snapshot

from nav_msgs.msg import OccupancyGrid, Odometry

import pytest

from std_msgs.msg import Bool, Empty

from std_srvs.srv import Trigger


def test_nav_odom_only_relays_fresh_explorer_driver_samples(recorder):
    sent = []
    recorder.odom_frames = {'robot1': 'odom'}
    recorder.odometry = {}
    recorder.nav_odom = SimpleNamespace(publish=sent.append)

    def observe(robot='robot1', frame='odom', seconds=2, speed=.12):
        message = Odometry()
        message.header.frame_id = frame
        message.header.stamp.sec = seconds
        message.twist.twist.linear.x = speed
        recorder.on_odometry(robot, message)
        return message

    sample = observe()
    observe(robot='robot2')
    observe(frame='map')
    observe(seconds=1)
    observe(speed=float('nan'))
    assert sent == [sample]


@pytest.fixture
def recorder(tmp_path):
    """Keep control of ROS time, stop acknowledgement and upload completion."""
    node = Part1Recorder.__new__(Part1Recorder)
    node.clock = SimpleNamespace(nanoseconds=2_000_000_000)
    node.get_clock = lambda: SimpleNamespace(now=lambda: node.clock)
    node.get_logger = lambda: SimpleNamespace(
        info=lambda _: None, error=lambda _: None, warning=lambda _, **kwargs: None)
    node.run_dir = tmp_path
    node.started_wall, node.started_ns, node.use_sim_time = 'test', 1_000_000_000, False
    node.finishing_ns = node.submission = node.upload_job = None
    node.allow_incomplete = False
    node.explorer_stopped, node.stop_observed_ns = True, node.started_ns
    node.stationary_since = {'robot1': node.started_ns}
    node.robots = ['robot1']
    node.robot_row = lambda robot, now: {
        'robot_id': robot, 'status': 'localized', 'x': 0., 'y': 1., 'yaw': 0., 'stamp_s': 1.}
    node.organizer_transform, node.map_targets, node.summary, node.count = None, {}, {}, 0
    node.grid = OccupancyGrid(data=[0])
    node.grid.header.frame_id = 'map'
    node.grid.info.width = node.grid.info.height = 1
    node.grid.info.resolution = .05
    node.grid.info.origin.orientation.w = 1.
    node.enabled = []
    node.enabled_pub = SimpleNamespace(publish=node.enabled.append)
    node.summary_pub = SimpleNamespace(publish=lambda _: None)
    node.edge_ssh, node.edge_upload = 'team-edge', {'state': 'waiting'}
    node.jobs = []

    def submit(callback, source, target):
        assert callback is upload_snapshot
        assert source == tmp_path / 'submission' and target == 'team-edge'
        assert {file.name for file in source.iterdir()} == {'map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'}
        assert json.loads((tmp_path / 'timing_summary.json').read_text())['started_ns'] == node.started_ns
        node.jobs.append(Future())
        return node.jobs[-1]

    node.upload_pool = SimpleNamespace(submit=submit)
    return node


@pytest.mark.parametrize('automatic', [True, False])
def test_finish_waits_for_stop_and_exports_once_before_uploading(recorder, automatic):
    """Both finish paths wait for the measured stop and share one upload."""
    node = recorder
    if automatic:
        node.on_complete(Empty())
    else:
        assert node.finish(None, Trigger.Response()).success
    node.clock.nanoseconds += 299_000_000
    node.maybe_export()
    assert not node.jobs
    node.on_explorer_stopped(Bool(data=True))
    node.maybe_export()
    assert not node.jobs
    node.clock.nanoseconds += 1_000_000
    node.maybe_export()
    assert len(node.jobs) == 1
    assert node.finish(None, Trigger.Response()).success
    node.on_complete(Empty())
    node.maybe_export()
    assert node.edge_upload['state'] == 'uploading'
    node.jobs[0].set_result('team-edge:received')
    node.maybe_export()
    assert node.finish(None, Trigger.Response()).success
    assert node.enabled == [Bool(data=False)]
    assert len(node.jobs) == 1
    report = json.loads((node.run_dir / 'timing_summary.json').read_text())
    assert report['edge_upload'] == {'state': 'uploaded', 'destination': 'team-edge:received'}


@pytest.mark.parametrize('manual', [True, False])
def test_automatic_upload_waits_for_map_pose_unless_saved_at_deadline(recorder, manual):
    """Keep waiting for localization without blocking an explicit deadline save."""
    node = recorder
    localized = node.robot_row
    node.robot_row = lambda robot, now: {'robot_id': robot, 'status': 'unlocalized', 'stamp_s': 1.}
    node.on_complete(Empty())
    node.clock.nanoseconds += 300_000_000
    node.on_explorer_stopped(Bool(data=True))
    node.maybe_export()
    assert node.submission is None and not node.jobs
    if manual:
        assert node.finish(None, Trigger.Response()).success
    else:
        node.robot_row = localized
    node.maybe_export()
    assert len(node.jobs) == 1
    assert ('unlocalized' in (node.submission / 'robots.csv').read_text()) == manual


def test_failed_upload_retries_only_on_explicit_save_without_refreezing(recorder):
    """A second Save can succeed after the live map is gone."""
    node = recorder
    node.on_complete(Empty())
    node.clock.nanoseconds += 300_000_000
    node.maybe_export()
    assert not node.jobs  # A stopped message from before Finish is insufficient.
    node.on_explorer_stopped(Bool(data=True))
    node.maybe_export()
    original = (node.submission / 'map.yaml').read_bytes()
    node.jobs[0].set_exception(RuntimeError('offline'))
    node.maybe_export()
    assert node.edge_upload == {'state': 'failed', 'error': 'offline'}
    node.on_complete(Empty())
    node.maybe_export()
    assert len(node.jobs) == 1
    node.grid = None
    assert node.finish(None, Trigger.Response()).success
    assert len(node.jobs) == 2 and node.edge_upload['state'] == 'uploading'
    assert (node.submission / 'map.yaml').read_bytes() == original


def test_no_upload_without_configuration_or_before_start(recorder):
    """Preserve the local-only workflow and ignore premature completion."""
    node = recorder
    path, node.run_dir = node.run_dir, None
    node.on_complete(Empty())
    assert not node.finish(None, Trigger.Response()).success
    assert node.finishing_ns is None and not node.enabled
    node.run_dir = path
    node.upload_pool = node.edge_upload = None
    assert node.finish(None, Trigger.Response()).success
    node.clock.nanoseconds += 300_000_000
    node.on_explorer_stopped(Bool(data=True))
    node.maybe_export()
    assert node.submission.is_dir() and not node.jobs
