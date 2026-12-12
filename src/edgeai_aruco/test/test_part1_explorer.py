from types import SimpleNamespace

from action_msgs.msg import GoalStatus

from edgeai_aruco.part1_explorer import (
    FAILED_FRONTIER_RETRY_NS,
    MRTSPExplorerNode,
    Part1Explorer,
)


def test_aborted_frontier_yields_to_alternatives_and_becomes_eligible_again(monkeypatch):
    clock = SimpleNamespace(nanoseconds=0)
    explorer = Part1Explorer.__new__(Part1Explorer)
    explorer.get_clock = lambda: SimpleNamespace(now=lambda: clock)
    explorer.publish_stopped = lambda: None
    explorer._frontier_match_tolerance_m = lambda: 0.25
    explorer.failed_frontiers = {}
    explorer.run_enabled = True
    explorer.current_dispatch_id = 1
    explorer.active_target = (1.0, 0.0)
    explorer.get_logger = lambda: SimpleNamespace(info=lambda _message: None)
    monkeypatch.setattr(MRTSPExplorerNode, '_goal_result_callback', lambda *args: None)
    monkeypatch.setattr(MRTSPExplorerNode, '_compute_frontier_order',
                        lambda _self, frontiers, _map, _robot: list(range(len(frontiers))))

    aborted = SimpleNamespace(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_ABORTED))
    explorer._goal_result_callback(aborted, 1, 'frontier')

    shifted = SimpleNamespace(center_point=(1.1, 0.0))
    alternative = SimpleNamespace(center_point=(2.0, 0.0))
    assert explorer._compute_frontier_order([shifted, alternative], None, None) == [1]
    assert explorer._compute_frontier_order([shifted], None, None) == []

    clock.nanoseconds = FAILED_FRONTIER_RETRY_NS
    assert explorer._compute_frontier_order([shifted, alternative], None, None) == [0, 1]
