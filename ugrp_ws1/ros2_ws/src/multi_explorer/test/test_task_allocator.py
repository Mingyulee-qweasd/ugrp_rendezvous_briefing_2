"""TaskAllocator coalition(식12) 단위 테스트 — ROS 비의존, 순수 Python."""
from multi_explorer.core.task_allocator import TaskAllocator


def _mk(coalition=True):
    """coalition on/off TaskAllocator 인스턴스 생성."""
    a = TaskAllocator(num_robots=3, max_speed=1.0)
    a.configure({'cost': {'alpha': 3.0, 'beta': 0.5, 'gamma': 0.5,
                          'miss_penalty': 1000.0, 'eps': 1.0},
                 'coalition': {'enabled': coalition, 'r': 0.5, 'min_duration': 0.5},
                 'robots': {'max_speed': 1.0}})
    return a


def _sizes(out):
    """{rid: coalition_size | 'EXPLORE'} 요약."""
    return {r: (v['coalition_size'] if isinstance(v, dict) else v)
            for r, v in out.items()}


def test_effective_duration_geometric():
    """effective_duration 이 base·r^(n-1) (등비) 인지 확인."""
    a = _mk()
    assert a.effective_duration(30, 1) == 30.0
    assert a.effective_duration(30, 2) == 15.0
    assert a.effective_duration(30, 3) == 7.5


def test_coalition_forms_for_tight_deadline():
    """1대로 마감 불가한 task 에 coalition(≥2대)이 형성되는지."""
    a = _mk(coalition=True)
    robots = {0: (0.0, 0.0), 1: (0.5, 0.0), 2: (0.0, 0.5)}
    tasks = [{'id': 1, 'position': (0.0, 0.0), 'base_duration': 30, 'deadline': 20.0}]
    out = _sizes(a.allocate(robots, tasks, {0: 1, 1: 1, 2: 1}, now=0.0))
    assigned = [v for v in out.values() if isinstance(v, int)]
    assert assigned, 'coalition 이 형성되지 않음'
    assert max(assigned) >= 2, '한 task 에 2대 이상 배정돼야 함'


def test_no_coalition_when_disabled():
    """coalition off 면 1대로 불가한 빡빡한 task 를 못 해 전원 EXPLORE."""
    a = _mk(coalition=False)
    robots = {0: (0.0, 0.0), 1: (0.5, 0.0), 2: (0.0, 0.5)}
    tasks = [{'id': 1, 'position': (0.0, 0.0), 'base_duration': 30, 'deadline': 20.0}]
    out = _sizes(a.allocate(robots, tasks, {0: 1, 1: 1, 2: 1}, now=0.0))
    assert all(v == 'EXPLORE' for v in out.values()), \
        'coalition off 면 마감초과 task 는 배정 불가'


def test_feasibility_flips_with_group_size():
    """2대면 feasible 해지는 task(마감18s, base30: 1→불가, 2→15 가능)가 배정되는지."""
    a = _mk(coalition=True)
    robots = {0: (0.0, 0.0), 1: (0.0, 0.0)}
    tasks = [{'id': 1, 'position': (0.0, 0.0), 'base_duration': 30, 'deadline': 18.0}]
    out = _sizes(a.allocate(robots, tasks, {0: 0, 1: 0}, now=0.0))
    assert list(out.values()).count(2) == 2, '2대 coalition 으로 feasible 해져 배정돼야 함'
