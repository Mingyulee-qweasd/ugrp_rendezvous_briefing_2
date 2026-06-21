"""발견 시점 단독수행 feasibility (feasible_alone) 단위 테스트 — ROS 비의존.

feasible_alone(now, robot_xy, task_xy, base_duration, deadline, max_speed):
  eta = now + dist(robot,task)/max_speed + base_duration  ≤  deadline.
  deadline=None 이면 True (마감 시계 안 돎 = 시간 압박 없음).
"""
from multi_explorer.core.task_allocator import feasible_alone


def test_feasible_when_in_time():
    # dist=5, v=1 → eta = 0 + 5 + 10 = 15 ≤ 20 → 가능
    assert feasible_alone(0.0, (0, 0), (3, 4), 10.0, 20.0, 1.0) is True


def test_infeasible_when_deadline_tight():
    # eta = 15 > 12 → 불가 (랑데부로 미룸)
    assert feasible_alone(0.0, (0, 0), (3, 4), 10.0, 12.0, 1.0) is False


def test_none_deadline_always_feasible():
    assert feasible_alone(0.0, (0, 0), (100, 100), 999.0, None, 1.0) is True


def test_speed_scales_travel():
    # dist=10, base=0. v=2 → eta=5 ≤ 6 가능 ; v=1 → eta=10 > 6 불가
    assert feasible_alone(0.0, (0, 0), (10, 0), 0.0, 6.0, 2.0) is True
    assert feasible_alone(0.0, (0, 0), (10, 0), 0.0, 6.0, 1.0) is False


def test_boundary_eta_equals_deadline():
    # dist=0, base=10, v=1 → eta=10 == deadline 10 → True (<=)
    assert feasible_alone(0.0, (0, 0), (0, 0), 10.0, 10.0, 1.0) is True


def test_now_offset_counts():
    # now=8, dist=0, base=10 → eta=18 > 15 → 불가
    assert feasible_alone(8.0, (0, 0), (0, 0), 10.0, 15.0, 1.0) is False
