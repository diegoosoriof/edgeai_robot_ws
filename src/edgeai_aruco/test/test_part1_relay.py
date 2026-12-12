from types import SimpleNamespace

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from tf2_msgs.msg import TFMessage

from edgeai_aruco.part1_relay import ParkedRobotRelay


def test_only_the_parked_robots_own_map_anchor_joins_the_explorer_tf():
    relay = SimpleNamespace(odom_frame='odom', frames={'odom': 'robot2/odom'},
                           frame=lambda name: f'robot2/{name}')

    def frames(parent, child):
        transform = TransformStamped(child_frame_id=child)
        transform.header.frame_id = parent
        return transform

    message = TFMessage(transforms=[
        frames('map', 'odom'), frames('odom', 'base'), frames('map', 'unrelated'),
        frames('world', 'odom'),
    ])
    relayed = list(ParkedRobotRelay.local_transforms(relay, message, include_localization=True))
    assert [(tf.header.frame_id, tf.child_frame_id) for tf in relayed] == [
        ('map', 'robot2/odom'), ('robot2/odom', 'robot2/base'),
    ]


def test_map_relay_sends_changed_cells_but_not_repeated_slam_publications():
    messages = []
    relay = SimpleNamespace(last_map=None, shared_map=SimpleNamespace(publish=messages.append))
    for stamp, cell in [(1, 0), (2, 0), (3, 100)]:
        grid = OccupancyGrid(data=[cell])
        grid.header.frame_id = 'map'
        grid.header.stamp.sec = stamp
        grid.info.map_load_time.sec = stamp
        ParkedRobotRelay.on_map(relay, grid)
    assert [message.header.stamp.sec for message in messages] == [1, 3]
