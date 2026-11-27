import math

import numpy as np
import pytest

from tony_slam_traffic.start_recovery import center_cost, find_exit
from tony_slam_traffic.topology_geometry import CenterCostmap, ObservedGrid


def maps():
    cells = np.zeros((31, 31), dtype=np.uint8)
    cells[:, :15] = 254
    cm = CenterCostmap(cells, .04, [0., 0.])
    known = ObservedGrid(np.zeros_like(cells), .04, [0., 0.])
    start = np.array([.56, .6])
    outline = np.array([[-.1, -.1], [.12, -.1], [.12, .1], [-.1, .1]])
    return cm, known, start, outline


@pytest.mark.parametrize('yaw,sign', [(0., 1), (math.pi, -1)])
def test_exit_by_forward_or_reverse(yaw, sign):
    cm, grid, start, outline = maps()
    turn, travel, end = find_exit(cm, [(grid, start, yaw)] * 2, outline, [.9, .6])
    assert center_cost(cm, start) == 254 and center_cost(cm, end) == 0
    assert abs(turn) < 1e-8 and travel * sign > 0


def test_sideways_exit_requires_rotation():
    cm, grid, start, outline = maps()
    turn, travel, end = find_exit(cm, [(grid, start, math.pi/2)] * 2, outline)
    assert abs(turn) > .1 and center_cost(cm, end) == 0


@pytest.mark.parametrize('obstacle', [100, -1])
def test_swept_outline_blocked_even_with_free_center(obstacle):
    cm, grid, start, outline = maps()
    cells = np.zeros((31, 31), np.int16)
    cells[:, 15] = obstacle
    local = ObservedGrid(cells, .04, [0., 0.])
    assert find_exit(cm, [(grid, start, 0.), (local, start, 0.)], outline) is None


def test_free_start_invalid_goal():
    cm, grid, start, outline = maps()
    assert center_cost(cm, [.8, .6]) == 0
    assert find_exit(cm, [(grid, np.array([.8, .6]), 0.)], outline, start) is None


def test_recovery_drains_behavior_and_rechecks_stopped_pose_before_resending_goal():
    from pathlib import Path
    from runpy import run_path
    from types import SimpleNamespace
    from unittest.mock import Mock

    from geometry_msgs.msg import TransformStamped
    from nav2_msgs.action import DriveOnHeading

    course = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/full_course_mission.py'))['CourseMission']
    cm, grid, start, outline = maps()
    client = Mock()
    handle = client.send_goal_async.return_value.result.return_value
    result = handle.get_result_async.return_value
    result.done.return_value = False
    target = dict(x=.9, y=.6, yaw=0., kind='corner')
    n = SimpleNamespace(mode='hold', center_costmap=cm, grid=grid, local_grid=grid,
                        travel_outline=outline, tf=Mock(), pose=lambda: (start, 0.),
                        escape_clients={DriveOnHeading: client}, cfg={}, speed=0.,
                        traffic={'stop_required':False}, course_stage='outer', get_logger=Mock(),
                        endpoint_invalid=Mock(return_value=False), navigate=Mock())
    transform = TransformStamped()
    transform.transform.rotation.w = 1.
    transform.transform.translation.x, transform.transform.translation.y = start
    n.tf.lookup_transform.return_value = transform
    course.begin_recovery(n, 'outer_goal', target)
    course.recovery_step(n)
    client.send_goal_async.assert_called_once()
    assert n.mode == 'nav'
    start[0] = .65
    course.recovery_step(n)
    assert n.recovery['action'].canceled and n.mode == 'hold'
    n.navigate.assert_not_called()
    result.done.return_value = True
    result.result.return_value.status = 5
    n.speed = .015
    course.recovery_step(n)
    n.navigate.assert_not_called()
    n.speed = 0.
    course.recovery_step(n)
    n.navigate.assert_called_once_with([.9, .6], 0., 'corner')
    assert n.recovery is None
