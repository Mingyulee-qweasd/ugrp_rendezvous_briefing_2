"""
core/task_allocator.py

합동(explore/task) 할당기 — IROS 2022 식12 구조 기반 + per-task deadline 재설계.
순수 Python, ROS 의존 없음.

목적함수(최대화): 각 로봇 k 를 {task j} 또는 {EXPLORE} 중 하나에 배정.
  value(k) = (task j 면)   α·급박도(j) − β·완료시간(k,j)   [마감 초과면 −M]
           = (EXPLORE 면)  γ·정보이득(k)
  급박도(j)   = 1/max(eps, deadline_j − now)      # deadline 임박할수록 ↑
  완료시간(k,j)= ‖x_k−p_j‖ / max_speed + T_j(n)    # 이동 + 수행
  T_j(n)      = max(min_dur, base_duration · r^(n-1))   # coalition(현재 dormant, n=1)
각 항은 후보들 사이에서 [0,1] 정규화 후 가중. task 는 1:1(coalition off)로 unique 배정.
해법: 전수 매칭(작은 규모) 최대화 + (안전망) ConflictResolver.

오픈소스 대응: utils/allocateTasks.m (totalObj = task완료/coalition + 탐사엔트로피).
"""
import math

# 기본 가중치 (config 로 덮어씀). 정규화 항 기준 상대 가중.
ALPHA, BETA, GAMMA = 1.5, 0.5, 1.0
MISS_PENALTY = 1000.0
EPS = 1.0
COALITION_R = 0.5
COALITION_MIN = 0.5
MAX_ASSIGN_ROBOTS = 8   # 전수 탐색 안전 상한


class TaskAllocator:
    """발견된 task 와 탐사 옵션을 로봇에 합동 배정."""

    def __init__(self, num_robots=3, alpha=ALPHA, beta=BETA, gamma=GAMMA,
                 miss_penalty=MISS_PENALTY, eps=EPS, max_speed=0.26,
                 coalition_enabled=False, coalition_r=COALITION_R,
                 coalition_min=COALITION_MIN):
        self.num_robots = num_robots
        self.alpha = alpha
        self.beta = beta
        self.gamma = gamma
        self.miss_penalty = miss_penalty
        self.eps = eps
        self.max_speed = max(1e-3, max_speed)
        self.coalition_enabled = coalition_enabled
        self.coalition_r = coalition_r
        self.coalition_min = coalition_min
        self.tasks = []  # legacy (add_task 용)

    def configure(self, cfg: dict):
        """scenario_loader 의 cfg dict 로 가중치/속도/coalition 설정."""
        c = cfg.get('cost', {})
        self.alpha = c.get('alpha', self.alpha)
        self.beta = c.get('beta', self.beta)
        self.gamma = c.get('gamma', self.gamma)
        self.miss_penalty = c.get('miss_penalty', self.miss_penalty)
        self.eps = c.get('eps', self.eps)
        co = cfg.get('coalition', {})
        self.coalition_enabled = co.get('enabled', self.coalition_enabled)
        self.coalition_r = co.get('r', self.coalition_r)
        self.coalition_min = co.get('min_duration', self.coalition_min)
        self.max_speed = max(1e-3, cfg.get('robots', {}).get('max_speed', self.max_speed))

    # --- legacy 호환 ---
    def add_task(self, task_pos: tuple, priority: float = 1.0):
        self.tasks.append({'pos': task_pos, 'priority': priority, 'assigned': None})

    # --- coalition 수행시간 (dormant: n=1 → base) ---
    def effective_duration(self, base_duration: float, n: int = 1) -> float:
        n = max(1, n)
        return max(self.coalition_min, base_duration * (self.coalition_r ** (n - 1)))

    def allocate(self, robots: dict, tasks: list,
                 explore_value: dict = None, now: float = 0.0) -> dict:
        """
        Args:
            robots: {robot_id: (x, y)}  — 참여(통신) 로봇 위치
            tasks:  [{'id', 'position':(x,y), 'base_duration', 'deadline'(절대 sim-time τ_e)}]
                    (deadline 은 호출자가 mode 에 맞춰 절대 시각으로 해결해 전달)
            explore_value: {robot_id: float}  — 로봇별 탐사 정보이득(없으면 0)
            now: 현재 sim time
        Returns:
            {robot_id: {'task_id','position','duration'} | 'EXPLORE' | None}
        """
        rids = sorted(robots)
        if not rids:
            return {}
        if explore_value is None:
            explore_value = {r: 0.0 for r in rids}
        tids = [t['id'] for t in tasks]
        tmap = {t['id']: t for t in tasks}

        if not tids:  # 발견된 task 없음 → 전원 탐사
            return {r: 'EXPLORE' for r in rids}

        # --- 항 계산 ---
        urgency = {t['id']: 1.0 / max(self.eps, t['deadline'] - now) for t in tasks}
        comp = {}      # (rid, tid) -> 완료시간
        feas = {}      # (rid, tid) -> 마감 내 가능?
        for r in rids:
            rx, ry = robots[r]
            for t in tasks:
                tx, ty = t['position']
                dur = self.effective_duration(t['base_duration'], 1)
                ct = math.hypot(tx - rx, ty - ry) / self.max_speed + dur
                comp[(r, t['id'])] = ct
                feas[(r, t['id'])] = (now + ct) <= t['deadline']

        un = _normalize(urgency)
        cn = _normalize(comp)
        en = _normalize(explore_value)

        # --- 점수 ---
        task_score = {}
        for r in rids:
            for tid in tids:
                s = self.alpha * un[tid] - self.beta * cn[(r, tid)]
                if not feas[(r, tid)]:
                    s -= self.miss_penalty
                task_score[(r, tid)] = s
        expl_score = {r: self.gamma * en.get(r, 0.5) for r in rids}

        # --- 전수 최적 배정 (각 robot → task(unique) or EXPLORE) ---
        if len(rids) > MAX_ASSIGN_ROBOTS:
            match = self._greedy_assignment(rids, tids, task_score, expl_score)
        else:
            match = self._best_assignment(rids, tids, task_score, expl_score)

        out = {}
        for r in rids:
            tid = match.get(r)
            # 마감 불가능(미feas)한 task 가 배정됐으면 차라리 탐사
            if tid is None or not feas.get((r, tid), False):
                out[r] = 'EXPLORE'
            else:
                t = tmap[tid]
                out[r] = {'task_id': tid,
                          'position': [float(t['position'][0]), float(t['position'][1])],
                          'duration': self.effective_duration(t['base_duration'], 1)}
        return out

    def _best_assignment(self, rids, tids, task_score, expl_score):
        """Σ value(r) 최대화 (task unique). 작은 규모 전수."""
        best = {'val': None, 'match': None}

        def rec(i, used, cur, val):
            if i == len(rids):
                if best['val'] is None or val > best['val']:
                    best['val'] = val
                    best['match'] = dict(cur)
                return
            r = rids[i]
            cur[r] = None
            rec(i + 1, used, cur, val + expl_score[r])      # 탐사 옵션
            for tid in tids:                                 # task 옵션 (unique)
                if tid in used:
                    continue
                cur[r] = tid
                used.add(tid)
                rec(i + 1, used, cur, val + task_score[(r, tid)])
                used.discard(tid)
            cur[r] = None

        rec(0, set(), {}, 0.0)
        return best['match'] or {r: None for r in rids}

    def _greedy_assignment(self, rids, tids, task_score, expl_score):
        """규모 큰 경우 fallback: gain 큰 (r,t)부터 greedy."""
        cand = sorted(((task_score[(r, t)] - expl_score[r], r, t) for r in rids for t in tids),
                      key=lambda x: (-x[0], x[1], x[2]))
        match = {r: None for r in rids}
        used_r, used_t = set(), set()
        for gain, r, t in cand:
            if gain <= 0:
                break
            if r in used_r or t in used_t:
                continue
            match[r] = t
            used_r.add(r)
            used_t.add(t)
        return match


def _normalize(d: dict) -> dict:
    """값들을 [0,1] 로 min-max 정규화. 모두 같으면 0.5."""
    if not d:
        return {}
    vals = list(d.values())
    lo, hi = min(vals), max(vals)
    if hi <= lo:
        return {k: 0.5 for k in d}
    return {k: (v - lo) / (hi - lo) for k, v in d.items()}
