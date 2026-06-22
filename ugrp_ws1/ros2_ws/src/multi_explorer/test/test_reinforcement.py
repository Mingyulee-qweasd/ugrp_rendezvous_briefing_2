"""TaskManagerNode._deliverable_work(도착시간 반영 선형 완료모델) 단위 테스트.

증원 at-risk 판정의 핵심 함수. staticmethod 라 ROS init 없이 호출 가능
(import 단계서 rclpy 모듈만 필요 — 컨테이너 워크스페이스 기준).
"""
from multi_explorer.nodes.task_manager_node import TaskManagerNode

DW = TaskManagerNode._deliverable_work


def test_robot_at_task_full_window():
    """task 위치에 이미 있는 로봇 → 즉시 작업 → 전체 창(=dl−now) 기여."""
    assert DW({0: (0.0, 0.0)}, [0], 0.0, 0.0, 100.0, 0.0, 1.0) == 100.0


def test_traveling_robot_loses_window():
    """60m 거리(v=1 → 60s 이동) → 마감 100까지 40s 만 기여."""
    assert DW({0: (60.0, 0.0)}, [0], 0.0, 0.0, 100.0, 0.0, 1.0) == 40.0


def test_arrival_after_deadline_zero():
    """도착(120s)이 마감(100) 이후 → 기여 0(음수 클램프)."""
    assert DW({0: (120.0, 0.0)}, [0], 0.0, 0.0, 100.0, 0.0, 1.0) == 0.0


def test_two_robots_sum():
    """한 대 at-task(100) + 한 대 60m(40) → 합 140."""
    assert DW({0: (0.0, 0.0), 1: (60.0, 0.0)}, [0, 1], 0.0, 0.0, 100.0, 0.0, 1.0) == 140.0


def test_unknown_pos_assumed_present():
    """위치 미상 로봇 → now 부터 기여(전체 창)로 보수적 가정."""
    assert DW({}, [0], 0.0, 0.0, 100.0, 0.0, 1.0) == 100.0


def test_undertrigger_regression():
    """회귀: 코너 이동 중 로봇은 작업 시작 전 → 순진한 'now+base/n' 가정은 과대평가.
    base120·n=2·둘 다 50m(50s 이동)·마감100: now+base/n=60≤100 'feasible' 오판이지만,
    실제 deliverable=2·(100−50)=100<120 → infeasible(증원 필요) 로 올바르게 판정."""
    remaining, dl = 120.0, 100.0
    deliverable = DW({0: (50.0, 0.0), 1: (0.0, 50.0)}, [0, 1], 0.0, 0.0, dl, 0.0, 1.0)
    assert deliverable == 100.0
    assert deliverable < remaining, '이동시간 반영 → 과소트리거 안 함(증원 필요로 판정)'
