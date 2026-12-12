from pathlib import Path
from types import SimpleNamespace

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
import yaml

from edgeai_aruco.part1_record import Part1Recorder
from edgeai_aruco.registry import transform_detection


def test_stage1_keeps_one_map_position_for_a_competition_marker():
    catalog = Path(__file__).resolve().parents[1] / 'config/stage1_targets.yaml'
    camera = TransformStamped()
    recorder = SimpleNamespace(run_dir=Path('.'), finishing_ns=None, map_frame='map', started_ns=1_000_000_000,
                               targets=yaml.safe_load(catalog.read_text())['targets'], map_targets={},
                               target_distances={}, camera_frame='robot1/camera_optical_frame',
                               buffer=SimpleNamespace(lookup_transform=lambda *args: camera),
                               get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=4_000_000_000)))
    raw = Detection3D()
    raw.id = 'DICT_4X4_50:10'
    raw.header.frame_id = 'robot1/camera_optical_frame'
    raw.header.stamp = Time(sec=2)
    hypothesis = ObjectHypothesisWithPose()
    hypothesis.hypothesis.class_id = '10'
    hypothesis.pose.pose.position.x = .5
    hypothesis.pose.pose.orientation.w = 1.
    raw.bbox.center.orientation.w = 1.
    raw.results = [hypothesis]
    transform = TransformStamped()
    transform.header.frame_id = 'map'
    transform.child_frame_id = raw.header.frame_id
    transform.transform.translation.x = 2.
    transform.transform.translation.y = 1.
    transform.transform.rotation.w = 1.
    message = Detection3DArray(detections=[raw])
    message.header.frame_id = raw.header.frame_id
    Part1Recorder.on_targets(recorder, 'robot1', message)
    assert not recorder.map_targets
    message.header.frame_id = 'map'
    message.detections = [transform_detection(raw, transform)]
    Part1Recorder.on_targets(recorder, 'robot1', message)
    Part1Recorder.on_targets(recorder, 'robot1', message)
    message.detections[0].header.stamp = Time(sec=3)
    message.detections[0].results[0].pose.pose.position.x = 4.
    Part1Recorder.on_targets(recorder, 'robot1', message)
    stamp, target = recorder.map_targets[10]
    assert len(recorder.map_targets) == 1 and stamp == 2_000_000_000
    assert target == {'target_id': 'C4', 'marker_id': 10, 'type': 'cooperative_rescue',
                      'x': 2.5, 'y': 1., 'robots_required': 2, 'stamp_s': 1.}
