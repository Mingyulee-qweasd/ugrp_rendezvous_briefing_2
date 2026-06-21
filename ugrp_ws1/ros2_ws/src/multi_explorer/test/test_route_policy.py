"""식(9) 랑데부 위험 경로 정책(p_m vs p_k) 단위 테스트 — ROS 비의존."""
import numpy as np

from multi_explorer.core.rendezvous_manager import RendezvousManager
from multi_explorer.planning.astar_planner import astar
from multi_explorer.planning.path_utils import grid_path_to_world, path_length


def _two_routes():
    """벽+미지 통로가 있는 합성 맵에서 (p_m_len, n_unk, p_k_len) 계산."""
    m = np.zeros((20, 20), dtype=np.int8)
    m[5:20, 10] = 100          # 세로 벽
    m[5:9, 10] = -1            # 벽 위쪽 일부를 unknown 통로(미지 지름길)
    res, ox, oy = 1.0, 0.0, 0.0
    start, goal = (7, 2), (7, 18)
    grid_pm = (m > 50).astype(np.uint8)             # occupied 만 차단 (unknown 통행)
    grid_pk = ((m > 50) | (m < 0)).astype(np.uint8)  # known free 만 통행
    pm = astar(grid_pm, start, goal)
    pk = astar(grid_pk, start, goal)
    pm_len = path_length(grid_path_to_world(pm, res, ox, oy))
    pk_len = path_length(grid_path_to_world(pk, res, ox, oy))
    n_unk = sum(1 for (r, c) in pm if m[r, c] == -1)
    return pm_len, n_unk, pk_len


def test_shortcut_shorter_through_unknown():
    """미지통과 p_m 이 안전우회 p_k 보다 짧고 unknown 셀을 지나는지."""
    pm_len, n_unk, pk_len = _two_routes()
    assert pm_len < pk_len
    assert n_unk >= 1


def test_low_gamma_prefers_shortcut():
    """γ 가 작으면 미지통과(p_m) 선택."""
    pm_len, n_unk, pk_len = _two_routes()
    d = RendezvousManager(gamma=0.0).select_route_policy(pm_len, float(n_unk), pk_len)
    assert d['use_shortest'] is True


def test_high_gamma_prefers_safe():
    """γ 가 크면 안전우회(p_k) 선택."""
    pm_len, n_unk, pk_len = _two_routes()
    d = RendezvousManager(gamma=50.0).select_route_policy(pm_len, float(n_unk), pk_len)
    assert d['use_shortest'] is False
