"""
core/conflict_resolver.py

할당 후처리: 같은 task 가 2대 이상에 배정되는 것 방지 (불변식 i1).
순수 Python, ROS 의존 없음. 오픈소스 대응: conflict_avoidance.m

TaskAllocator 가 이미 unique 배정을 보장하지만, coalition off 상황의 안전망으로
중복 배정을 검사해 가까운(또는 낮은 id) 1대만 남기고 나머지는 EXPLORE 로 강등한다.
"""
import math


class ConflictResolver:
    """task 중복 배정 제거."""

    def __init__(self, min_separation=1.0):
        self.min_separation = min_separation

    def resolve(self, assignments: dict, robot_positions: dict = None) -> dict:
        """
        Args:
            assignments: {robot_id: {'task_id','position',...} | 'EXPLORE' | None}
            robot_positions: {robot_id: (x,y)} (있으면 더 가까운 로봇을 keeper 로)
        Returns:
            중복 제거된 assignments (중복 강등분은 'EXPLORE')
        """
        out = dict(assignments)
        keeper = {}  # task_id -> robot_id

        def dist(rid, a):
            if not robot_positions or rid not in robot_positions:
                return None
            rx, ry = robot_positions[rid]
            px, py = a['position']
            return math.hypot(px - rx, py - ry)

        for rid in sorted(assignments):
            a = assignments[rid]
            if not isinstance(a, dict) or 'task_id' not in a:
                continue
            tid = a['task_id']
            if tid not in keeper:
                keeper[tid] = rid
                continue
            # 충돌: 더 가까운 로봇을 남김
            kp = keeper[tid]
            d_new = dist(rid, a)
            d_old = dist(kp, assignments[kp])
            if d_new is not None and d_old is not None and d_new < d_old:
                out[kp] = 'EXPLORE'   # 기존 keeper 강등
                keeper[tid] = rid
            else:
                out[rid] = 'EXPLORE'  # 신규 강등
        return out
