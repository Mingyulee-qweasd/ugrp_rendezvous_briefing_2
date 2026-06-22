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


def feasible_alone(now, robot_xy, task_xy, base_duration, deadline, max_speed):
    """단독수행 feasibility: 한 로봇이 지금 출발해 마감 내 task 를 끝낼 수 있나.

    eta = now + 이동시간(거리/속도) + base_duration  ≤  deadline.
    deadline=None(마감 시계 안 돎)이면 항상 True.
    발견(detection) 시점에 로봇이 "혼자 가능?"을 판단하는 데 사용 (식10 위치 = 발견 시점).
    """
    if deadline is None:
        return True
    v = max_speed if max_speed > 1e-6 else 1e-6
    dist = math.hypot(robot_xy[0] - task_xy[0], robot_xy[1] - task_xy[1])
    return now + dist / v + base_duration <= deadline


def rz_decide(robot_xy, rv_xy, base_duration, max_speed, eV):
    """참조 오픈소스 rzDecide(최소판) — 발견 시점 'solo vs 랑데부' 결정 (크기 기반, 마감 미사용).
    랑데부 이동시간 < (base − eV) 이면 True(랑데부로 미뤄 coalition). 작은 task 면 False(혼자).
    """
    v = max_speed if max_speed > 1e-6 else 1e-6
    travel_rv = math.hypot(robot_xy[0] - rv_xy[0], robot_xy[1] - rv_xy[1]) / v
    return travel_rv < base_duration - eV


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
        self.coalition_reinforcement = False   # under-staffed-start (configure 로 설정)
        self.delta = 0.0          # battery 스트레스 가중 (cost.delta)
        self.drain_move = 0.0     # battery drain_per_meter (energy feasibility 추정)
        self.drain_task = 0.0     # battery drain_task_per_sec
        self.tasks = []  # legacy (add_task 용)

    def configure(self, cfg: dict):
        """scenario_loader 의 cfg dict 로 가중치/속도/coalition 설정."""
        c = cfg.get('cost', {})
        self.alpha = c.get('alpha', self.alpha)
        self.beta = c.get('beta', self.beta)
        self.gamma = c.get('gamma', self.gamma)
        self.miss_penalty = c.get('miss_penalty', self.miss_penalty)
        self.eps = c.get('eps', self.eps)
        self.delta = c.get('delta', self.delta)
        co = cfg.get('coalition', {})
        self.coalition_enabled = co.get('enabled', self.coalition_enabled)
        self.coalition_r = co.get('r', self.coalition_r)
        self.coalition_min = co.get('min_duration', self.coalition_min)
        self.coalition_reinforcement = co.get('reinforcement', self.coalition_reinforcement)
        self.max_speed = max(1e-3, cfg.get('robots', {}).get('max_speed', self.max_speed))
        b = cfg.get('battery', {})
        self.drain_move = b.get('drain_per_meter', self.drain_move)
        self.drain_task = b.get('drain_task_per_sec', self.drain_task)

    # --- legacy 호환 ---
    def add_task(self, task_pos: tuple, priority: float = 1.0):
        self.tasks.append({'pos': task_pos, 'priority': priority, 'assigned': None})

    # --- coalition 수행시간 (dormant: n=1 → base) ---
    def effective_duration(self, base_duration: float, n: int = 1) -> float:
        n = max(1, n)
        return max(self.coalition_min, base_duration / n)   # 선형: N대=N배 → base/n (논문 식12 Ln/k 정합)

    def allocate(self, robots: dict, tasks: list,
                 explore_value: dict = None, now: float = 0.0,
                 battery: dict = None, robot_caps: dict = None) -> dict:
        """
        Args:
            robots: {robot_id: (x, y)}  — 참여(통신) 로봇 위치
            tasks:  [{'id', 'position':(x,y), 'base_duration', 'deadline'(절대 sim-time τ_e)}]
                    (deadline 은 호출자가 mode 에 맞춰 절대 시각으로 해결해 전달)
            explore_value: {robot_id: float}  — 로봇별 탐사 정보이득(없으면 0)
            now: 현재 sim time
        Returns:
            {robot_id: {'task_id','position','duration','coalition_size'} | 'EXPLORE' | None}

        coalition_enabled 이면 한 task 에 N대까지 배정(식12) — 그룹크기 N 에 대해
        effective_duration(base, N) 의 geometric 단축을 목적함수·feasibility 에 반영한다.
        오픈소스 utils/robots.m:343-396 의 combinator 전수탐색에 대응.
        """
        rids = sorted(robots)
        if not rids:
            return {}
        if explore_value is None:
            explore_value = {r: 0.0 for r in rids}
        tids = [t['id'] for t in tasks]
        tmap = {t['id']: t for t in tasks}
        batt = battery or {}                    # rid -> 배터리%
        caps = robot_caps or {}                 # rid -> set(능력)
        req = {tid: tmap[tid].get('required_capability') for tid in tids}   # task 필요 능력

        def capable(r, tid):   # 전원 보유: 능력 없는 (robot,task) 는 후보서 배제
            return req[tid] is None or (r in caps and req[tid] in caps[r])

        if not tids:  # 발견된 task 없음 → 전원 탐사
            return {r: 'EXPLORE' for r in rids}

        # --- 항 계산 ---
        urgency = {t['id']: 1.0 / max(self.eps, t['deadline'] - now) for t in tasks}
        travel = {}    # (rid, tid) -> 이동시간(초)
        for r in rids:
            rx, ry = robots[r]
            for t in tasks:
                tx, ty = t['position']
                travel[(r, t['id'])] = math.hypot(tx - rx, ty - ry) / self.max_speed

        un = _normalize(urgency)
        en = _normalize(explore_value)
        # 완료시간 정규화. 범위 = [최속(전대 coalition), 최저속(단일 로봇 이동+base)].
        # coalition 완료시간이 범위 밖으로 나가 점수가 폭발하지 않도록 [0,1] 클램프.
        base_comp = {(r, tid): travel[(r, tid)] + self.effective_duration(tmap[tid]['base_duration'], 1)
                     for r in rids for tid in tids}
        n_max = len(rids) if self.coalition_enabled else 1
        chi = max(base_comp.values())
        clo = min(self.effective_duration(tmap[tid]['base_duration'], n_max) for tid in tids)

        def comp_norm(v):
            if chi <= clo:
                return 0.5
            return min(1.0, max(0.0, (v - clo) / (chi - clo)))

        expl_score = {r: self.gamma * en.get(r, 0.5) for r in rids}

        def group_eval(tid, group):
            """task tid 에 group(로봇들) 배정 시 (목적값, feasible). N대면 geometric 단축."""
            n = len(group) if self.coalition_enabled else 1
            comp_time = max(travel[(r, tid)] for r in group) + self.effective_duration(
                tmap[tid]['base_duration'], n)
            # under-staffed-start: 증원 ON 이면 feasibility 를 '도달가능 최대 coalition(num_robots)' 기준으로
            # → 부족 인원 starter 도 commit(증원이 탑업). 단 value 는 현 group 실제 완료시간(comp_time) 기준 →
            # 부족 인원=낮은 가치 → allocator 는 fuller group 우선, 남는 로봇만 starter (1+1+1 spread 회피).
            if self.coalition_reinforcement and self.coalition_enabled:
                comp_feas = (max(travel[(r, tid)] for r in group)
                             + self.effective_duration(tmap[tid]['base_duration'], self.num_robots))
            else:
                comp_feas = comp_time
            feasible = (now + comp_feas) <= tmap[tid]['deadline']
            # battery: 로봇 에너지 E = drain_move·거리 + drain_task·수행시간(eff). 거리=travel·max_speed.
            # 하드: battery < E·1.3(직선↔경로 마진) → infeasible. 소프트: max(E/battery) 벌점(max-min longevity).
            stress = 0.0
            if self.delta > 0.0 and batt:
                eff = self.effective_duration(tmap[tid]['base_duration'], n)
                for r in group:
                    e = self.drain_move * travel[(r, tid)] * self.max_speed + self.drain_task * eff
                    b = batt.get(r, 100.0)
                    if b < e * 1.3:
                        feasible = False
                    stress = max(stress, e / max(b, 1e-6))
            val = self.alpha * un[tid] - self.beta * comp_norm(comp_time) - self.delta * stress
            if not feasible:
                val -= self.miss_penalty
            return val, feasible

        # --- 전수 최적 배정 (coalition 이면 한 task 에 N대 허용) ---
        if len(rids) > MAX_ASSIGN_ROBOTS:
            single_gain = {(r, tid): self.alpha * un[tid] - self.beta * comp_norm(base_comp[(r, tid)])
                           - expl_score[r] for r in rids for tid in tids}
            match = self._greedy_assignment(rids, tids, single_gain, self.coalition_enabled)
        else:
            match = self._best_assignment(rids, tids, group_eval, expl_score,
                                          self.coalition_enabled, capable=capable)

        # --- 출력: feasible 한 그룹만 배정, 나머지 EXPLORE ---
        groups = {}
        for r in rids:
            tid = match.get(r)
            if tid is not None:
                groups.setdefault(tid, []).append(r)
        out = {}
        for r in rids:
            tid = match.get(r)
            if tid is None or not group_eval(tid, groups[tid])[1]:
                out[r] = 'EXPLORE'
            else:
                t = tmap[tid]
                out[r] = {'task_id': tid,
                          'position': [float(t['position'][0]), float(t['position'][1])],
                          'duration': float(t['base_duration']),
                          'coalition_size': len(groups[tid])}
        return out

    def _best_assignment(self, rids, tids, group_eval, expl_score, allow_coalition, capable=None):
        """Σ value 최대화. coalition 이면 한 task 에 N대 허용(전수). 작은 규모."""
        best = {'val': None, 'match': None}

        def rec(i, used, cur):
            if i == len(rids):
                groups = {}
                val = 0.0
                for r in rids:
                    t = cur.get(r)
                    if t is None:
                        val += expl_score[r]               # 탐사 항
                    else:
                        groups.setdefault(t, []).append(r)
                for t, g in groups.items():                # task 그룹 항 (그룹크기 N 반영)
                    val += group_eval(t, g)[0]
                if best['val'] is None or val > best['val']:
                    best['val'] = val
                    best['match'] = dict(cur)
                return
            r = rids[i]
            cur[r] = None
            rec(i + 1, used, cur)                           # 탐사 옵션
            for tid in tids:                                # task 옵션
                if (not allow_coalition) and tid in used:
                    continue
                if capable is not None and not capable(r, tid):   # 전원 보유 하드필터
                    continue
                cur[r] = tid
                added = False
                if not allow_coalition:
                    used.add(tid)
                    added = True
                rec(i + 1, used, cur)
                if added:
                    used.discard(tid)
            cur[r] = None

        rec(0, set(), {})
        return best['match'] or {r: None for r in rids}

    def _greedy_assignment(self, rids, tids, single_gain, allow_coalition):
        """규모 큰 경우 fallback: gain 큰 (r,t)부터 greedy (단일-로봇 근사 점수)."""
        cand = sorted(((single_gain[(r, t)], r, t) for r in rids for t in tids),
                      key=lambda x: (-x[0], x[1], x[2]))
        match = {r: None for r in rids}
        used_r, used_t = set(), set()
        for gain, r, t in cand:
            if gain <= 0:
                break
            if r in used_r or ((not allow_coalition) and t in used_t):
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
