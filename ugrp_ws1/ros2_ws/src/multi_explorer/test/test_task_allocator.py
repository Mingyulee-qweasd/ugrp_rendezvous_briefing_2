"""TaskAllocator(식12-inspired) 단위 테스트 — ROS 비의존, 순수 Python.

coalition(선형 완료) + capability 전원보유 하드필터 + battery feasibility +
under-staffed 증원(starter commit) 커버.
"""
from multi_explorer.core.task_allocator import TaskAllocator


def _mk(coalition=True, reinforcement=False, delta=0.0,
        drain_move=0.0, drain_task=0.0):
    """coalition/증원/battery 옵션을 받는 TaskAllocator 인스턴스 생성(max_speed=1)."""
    a = TaskAllocator(num_robots=3, max_speed=1.0)
    a.configure({'cost': {'alpha': 3.0, 'beta': 0.5, 'gamma': 0.5, 'delta': delta,
                          'miss_penalty': 1000.0, 'eps': 1.0},
                 'coalition': {'enabled': coalition, 'r': 0.5, 'min_duration': 0.5,
                               'reinforcement': reinforcement},
                 'battery': {'drain_per_meter': drain_move, 'drain_task_per_sec': drain_task},
                 'robots': {'max_speed': 1.0}})
    return a


def _sizes(out):
    """{rid: coalition_size | 'EXPLORE'} 요약."""
    return {r: (v['coalition_size'] if isinstance(v, dict) else v)
            for r, v in out.items()}


def test_effective_duration_linear():
    """effective_duration 이 선형(base/n) 인지 확인 — 지수(geometric) 아님."""
    a = _mk()
    assert a.effective_duration(30, 1) == 30.0
    assert a.effective_duration(30, 2) == 15.0
    assert a.effective_duration(30, 3) == 10.0


def test_coalition_forms_for_tight_deadline():
    """1대로 마감 불가한 task 에 coalition(≥2대)이 형성되는지(선형: base30 dl20 → 2대=15<20)."""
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


def test_capability_hard_filter():
    """필요 능력(B)을 가진 로봇만 task 후보 — 능력 없는 로봇엔 절대 배정 안 됨."""
    caps = {0: {'A'}, 1: {'A', 'B'}, 2: {'A'}}     # B 는 robot 1 만 보유
    a = _mk(coalition=True)
    robots = {0: (0.0, 0.0), 1: (5.0, 5.0), 2: (10.0, 10.0)}
    tasks = [{'id': 1, 'position': (5.0, 5.0), 'base_duration': 5, 'deadline': 100.0,
              'required_capability': 'B'}]
    out = a.allocate(robots, tasks, {0: 0, 1: 0, 2: 0}, now=0.0, robot_caps=caps)
    for r, v in out.items():
        if isinstance(v, dict) and v['task_id'] == 1:
            assert r == 1, 'B 없는 로봇에 task 가 배정됨(하드필터 실패)'
    assert isinstance(out[1], dict) and out[1]['task_id'] == 1, \
        '능력 보유+근접 로봇(1)에 배정돼야 함'


def test_battery_infeasibility_excludes_robot():
    """배터리 부족(E·1.3 미달) 로봇은 task infeasible → EXPLORE, 충분하면 배정."""
    # E = drain_move·dist + drain_task·eff = 1·10 + 0.5·20 = 20 → 필요 battery ≥ 26.
    a = _mk(coalition=False, delta=0.5, drain_move=1.0, drain_task=0.5)
    robots = {0: (0.0, 0.0)}
    tasks = [{'id': 1, 'position': (10.0, 0.0), 'base_duration': 20, 'deadline': 1000.0}]
    low = a.allocate(robots, tasks, {0: 0}, now=0.0, battery={0: 10.0})
    assert low[0] == 'EXPLORE', '배터리 10<26 이면 infeasible(EXPLORE) 이어야 함'
    ok = a.allocate(robots, tasks, {0: 0}, now=0.0, battery={0: 100.0})
    assert isinstance(ok[0], dict), '배터리 충분하면 배정돼야 함'


def test_understaffed_start_commits_starter():
    """증원 ON 이면 인원 부족 task 도 starter 로 commit(feasibility 를 num_robots 천장으로 판정).
    OFF 면 현 인원(1대 선형)으론 불가 → EXPLORE."""
    robots = {0: (0.0, 0.0)}     # 1대만 통신권
    tasks = [{'id': 1, 'position': (0.0, 0.0), 'base_duration': 60, 'deadline': 30.0}]
    off = _mk(coalition=True, reinforcement=False)
    assert off.allocate(robots, tasks, {0: 0}, now=0.0)[0] == 'EXPLORE', \
        '증원 OFF: 1대=60>30 불가 → EXPLORE'
    on = _mk(coalition=True, reinforcement=True)
    assert isinstance(on.allocate(robots, tasks, {0: 0}, now=0.0)[0], dict), \
        '증원 ON: feasibility 를 3대 천장(60/3=20<30)으로 봐 starter commit'
