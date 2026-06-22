"""
nodes/task_manager_node.py

ROS2 노드 — 중앙 합동(explore/task) 할당기.
랑데부 완료(/rendezvous_status) 시점에 1회: 발견된 task 취합 + 로봇 위치(oracle) +
로봇별 탐사 가치(frontier 수) 로 core/task_allocator 의 합동 cost 를 풀어
/task_allocation 을 발행한다.

규약: GT(/world_tasks) 는 쓰지 않는다 — 발견된 task(/{ns}/detected_tasks)만 할당.
오픈소스 대응: TaskAllocation_DS.m 호출부.
"""
#!/usr/bin/env python3
import json
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
import numpy as np

from multi_explorer.core.task_allocator import TaskAllocator
from multi_explorer.core.conflict_resolver import ConflictResolver
from multi_explorer.simulation.scenario_loader import ScenarioLoader

ROBOT_NS = ['tb3_0', 'tb3_1', 'tb3_2', 'tb3_3']
DEFAULT_SCENARIO_CONFIG = '/ros2_ws/src/multi_explorer/config/scenario_tasks.yaml'


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__('task_manager_node')
        self.declare_parameter('num_robots', 4)
        self.declare_parameter('scenario_config', DEFAULT_SCENARIO_CONFIG)
        self.declare_parameter('allocation_mode', '')   # '' → yaml allocation.mode
        self.declare_parameter('run_id', '')
        self.num_robots = int(self.get_parameter('num_robots').value)
        scen = self.get_parameter('scenario_config').get_parameter_value().string_value
        run_id = self.get_parameter('run_id').get_parameter_value().string_value

        self.cfg = ScenarioLoader(scen).load()
        self.deadline_mode = self.cfg['deadline']['mode']
        self.robot_caps = {r['id']: set(r.get('capability_set', []))
                           for r in self.cfg.get('robots', {}).get('list', [])}  # 능력 (heuristic 필터용)
        self.allocator = TaskAllocator(num_robots=self.num_robots)   # heuristic (폴백 겸용)
        self.allocator.configure(self.cfg)
        self.resolver = ConflictResolver()

        # 할당 모드 (heuristic | vlm)
        self.alloc_mode = (self.get_parameter('allocation_mode').get_parameter_value().string_value
                           or self.cfg.get('allocation', {}).get('mode', 'heuristic'))
        self._allow_coalition = bool(self.cfg.get('vlm', {}).get('allow_coalition', True))
        # heuristic coalition(식12) 활성화 여부 — true 면 allocator 가 한 task 에 N대 배정,
        # resolver 강등을 우회해 그 배정을 보존한다.
        self._coalition_enabled = bool(self.cfg.get('coalition', {}).get('enabled', False))
        # Plan B: 동적 증원(끝낸/자유 로봇이 진행 중 at-risk task 로 합류 → present↑). coalition.enabled 전제.
        self._reinforcement = bool(self.cfg.get('coalition', {}).get('reinforcement', False))
        self.coalition_r = float(self.cfg.get('coalition', {}).get('r', 0.5))
        self.vlm = None
        self._vlm_busy = False
        self._alloc_lock = threading.Lock()   # 발행/in_progress 변경 직렬화(VLM 스레드 vs executor)
        if self.alloc_mode == 'vlm':
            from multi_explorer.core.vlm_allocator import VLMAllocator
            run_dir = f'/ros2_ws/map_outputs/run_{run_id}/vlm' if run_id else None
            self.vlm = VLMAllocator(num_robots=self.num_robots, log_dir=run_dir,
                                    fallback=self.allocator, log_fn=self.get_logger().info)
            self.vlm.configure(self.cfg)

        # 상태
        self.detected = {}        # task_id -> task dict (전체 속성 + discovery_time)
        self.done = set()         # 완료된 task_id
        self.in_progress = {}     # task_id -> [(robot_id, 배정 sim_time), ...] — 수행 중(coalition N대 가능)
        self.task_progress = {}   # task_id -> 누적 작업량(work units) — 식10 release 시 보존, done 시 해제
        self.task_work = {}       # task_id -> 최신 진행분(work) — 'progress' 보고로 갱신(증원 remaining 추정)
        self.robot_pos = {}       # rid -> (x, y)  (oracle)
        self.frontier_count = {}  # rid -> int (탐사 가치 proxy)
        self.battery = {}         # rid -> float(%)              (VLM 입력)
        self.coverage = 0.0       # 전체 커버리지 %              (VLM 입력)
        self.merged_maps = {}     # rid -> (np.int8 (h,w), info)  (VLM 이미지)
        self.rv_point = None      # 최근 랑데부 좌표 [x,y]/None   (VLM 이미지)
        self.alloc_seq = 0
        self.inprogress_timeout = 200.0  # 이보다 오래된 in_progress 항목은 해제(backstop)

        # merged_map 은 robot_agent 와 동일 latched QoS 로 받아야 수신됨
        map_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        for i, ns in enumerate(ROBOT_NS[:self.num_robots]):
            self.create_subscription(String, f'/{ns}/detected_tasks',
                                     lambda m, i=i: self._detected_cb(m, i), 10)
            self.create_subscription(PoseStamped, f'/oracle_pose/{ns}',
                                     lambda m, i=i: self._pose_cb(m, i), 10)
            self.create_subscription(MarkerArray, f'/{ns}/frontiers',
                                     lambda m, i=i: self._frontier_cb(m, i), 10)
            self.create_subscription(Float32, f'/{ns}/battery',
                                     lambda m, i=i: self._battery_cb(m, i), 10)
            self.create_subscription(OccupancyGrid, f'/{ns}/merged_map',
                                     lambda m, i=i: self._merged_cb(m, i), map_qos)
        self.create_subscription(String, '/task_status', self._status_cb, 10)
        self.create_subscription(String, '/rendezvous_status', self._rv_status_cb, 10)
        self.create_subscription(Float32, '/coverage', self._coverage_cb, 10)

        self.alloc_pub = self.create_publisher(String, '/task_allocation', 10)
        self.meta_pub = self.create_publisher(String, '/task_allocation_meta', 10)
        # VLM/할당 결정 RViz 표시용 — 맵 상단 TEXT 마커(latched + 1Hz 재발행 → 늦은 구독자도 즉시)
        decision_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                                  reliability=QoSReliabilityPolicy.RELIABLE)
        self.decision_pub = self.create_publisher(MarkerArray, '/vlm_decision', decision_qos)
        self._decision_text = None
        self.create_timer(1.0, self._decision_timer)
        self.get_logger().info(
            f'Task Manager Node 시작 — mode={self.alloc_mode} '
            f'(deadline={self.deadline_mode}, coalition={self._coalition_enabled})')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ── 입력 콜백 ──
    def _detected_cb(self, msg, rid):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        tid = d.get('id')
        if tid is None:
            return
        # 같은 task 를 여러 로봇이 발견하면 가장 이른 discovery_time 유지
        prev = self.detected.get(tid)
        if prev is None or d.get('discovery_time', 1e18) < prev.get('discovery_time', 1e18):
            self.detected[tid] = d

    def _pose_cb(self, msg, rid):
        self.robot_pos[rid] = (msg.pose.position.x, msg.pose.position.y)

    def _frontier_cb(self, msg, rid):
        # ADD(=0) 마커 수 = 그 로봇의 frontier 수 (탐사 가치 proxy)
        self.frontier_count[rid] = sum(1 for m in msg.markers if m.action == 0)

    def _battery_cb(self, msg, rid):
        self.battery[rid] = float(msg.data)

    def _coverage_cb(self, msg):
        self.coverage = float(msg.data)

    def _merged_cb(self, msg, rid):
        # merged_map(관측 union) 만 — world_map(GT) 절대 미사용. VLM 이미지 입력용.
        h, w = msg.info.height, msg.info.width
        data = np.array(msg.data, dtype=np.int8).reshape((h, w))
        info = {'resolution': msg.info.resolution,
                'origin_x': msg.info.origin.position.x,
                'origin_y': msg.info.origin.position.y, 'height': h, 'width': w}
        self.merged_maps[rid] = (data, info)

    def _status_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        st = d.get('status')
        tid = d.get('task_id')
        rid = d.get('robot_id')
        if tid is None:
            return
        if st == 'done':             # 누가 완료하든 task 완료 → 전체 해제
            self.done.add(tid)
            self.detected.pop(tid, None)
            self.in_progress.pop(tid, None)
            self.task_progress.pop(tid, None)   # 완료 시 진행분 해제
        elif st == 'released':       # 로봇이 task 포기(budget/deadline) → 그 로봇 항목만 해제
            wd = float(d.get('work_done', 0.0))   # 진행분 보존(최대값) → 재배정 시 이어받음
            if wd > 0.0:
                self.task_progress[tid] = max(self.task_progress.get(tid, 0.0), wd)
            if tid in self.in_progress and rid is not None:
                self.in_progress[tid] = [(r, ts) for (r, ts) in self.in_progress[tid] if r != rid]
                if not self.in_progress[tid]:
                    self.in_progress.pop(tid, None)
            else:
                self.in_progress.pop(tid, None)
        elif st == 'claimed':        # 발견 시점 단독수행 선점 → in_progress 등록(랑데부 이중배정 차단)
            if rid is not None and tid not in self.done:
                lst = self.in_progress.setdefault(tid, [])
                if not any(r == rid for r, _ in lst):
                    lst.append((rid, self._now()))
        elif st == 'progress':       # Plan B: 수행 중 진행분 보고 → remaining 추정용(증원 판단)
            if tid not in self.done:
                self.task_work[tid] = max(self.task_work.get(tid, 0.0), float(d.get('work', 0.0)))

    def _rv_status_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if d.get('event') != 'complete':
            return
        participants = d.get('participants', list(range(self.num_robots)))
        self.rv_point = d.get('next_rv')   # 전체 만남이면 [x,y], 부분 만남이면 None
        # VLM 트리거: ≥2 모임 + 모인 로봇 중 task 수행 중 없음(수행 중 로봇 안 빼앗음)
        busy = {r for lst in self.in_progress.values() for (r, _) in lst}
        if (self.alloc_mode == 'vlm' and len(participants) >= 2
                and not any(r in busy for r in participants) and not self._vlm_busy):
            snap = self._gather(participants)
            has_help = snap and any(a['current_task_id'] is not None for a in snap['absent_robots'])
            if snap is not None and (snap['tasks'] or has_help):
                self._vlm_busy = True
                threading.Thread(target=self._vlm_worker, args=(snap,), daemon=True).start()
                return
        if len(participants) >= 2:
            self._allocate(participants)   # heuristic 동기 (또는 vlm 미트리거)

    # ── 합동 할당 ──
    def _effective_deadline(self, t):
        if self.deadline_mode == 'from_discovery':
            return float(t.get('discovery_time', 0.0)) + float(t['deadline_from_discovery'])
        return float(t['deadline_mission_start'])

    def _backstop_and_busy(self, now):
        """오래된 in_progress 항목 해제(backstop) + 현재 수행 중 로봇 집합 반환."""
        for tid in list(self.in_progress):
            kept = [(r, ts) for (r, ts) in self.in_progress[tid]
                    if now - ts <= self.inprogress_timeout]
            if kept:
                self.in_progress[tid] = kept
            else:
                self.in_progress.pop(tid, None)
        return {r for lst in self.in_progress.values() for (r, _) in lst}

    def _allocate(self, participants):
        """heuristic 동기 할당 (in_progress task 제외)."""
        now = self._now()
        busy = self._backstop_and_busy(now)
        robots = {r: self.robot_pos[r] for r in participants
                  if r in self.robot_pos and r not in busy}
        if not robots:
            return
        tasks = []
        for tid, t in self.detected.items():
            if tid in self.done or tid in self.in_progress:   # 완료/수행중 제외
                continue
            if self._effective_deadline(t) < now:             # 마감 초과(failed) → 할당 안 함
                continue
            tasks.append({'id': tid, 'position': tuple(t['position']),
                          'base_duration': t['base_duration'],
                          'deadline': self._effective_deadline(t),
                          'required_capability': t.get('required_capability')})
        explore_value = {r: float(self.frontier_count.get(r, 0)) for r in robots}
        assign = self.allocator.allocate(robots, tasks, explore_value, now=now,
                                         battery=dict(self.battery), robot_caps=self.robot_caps)
        if self._reinforcement:   # Plan B: EXPLORE 로 빠진 자유 로봇을 at-risk in_progress task 로 증원
            self._apply_reinforcement(assign, robots, now)
        # coalition 켜져 있으면 resolver 우회(의도된 N대 배정 보존), 아니면 1:1 안전망 적용.
        self._publish_assignment(assign, robots, now,
                                 use_resolver=not self._coalition_enabled, tasks=tasks)

    @staticmethod
    def _deliverable_work(robot_pos, robot_ids, tx, ty, dl, now, v):
        """선형 완료모델 + 도착시간 반영: 마감 dl 까지 robot_ids 가 task(tx,ty)에 쏟을 수 있는
        총 작업량(work-sec). 각 로봇은 현재 위치서 이동(now+거리/v) 후부터 1 unit/s 기여 →
        Σ max(0, dl − 도착시각). 코너로 이동 중인 로봇은 도착 전 기여 0 으로 반영(과소트리거 fix).
        robot_pos 를 인자로 받는 순수 함수(ROS 비의존) → 단위테스트 가능."""
        total = 0.0
        for r in robot_ids:
            pos = robot_pos.get(r)
            arrive = now if pos is None else now + float(np.hypot(tx - pos[0], ty - pos[1])) / v
            total += max(0.0, dl - arrive)
        return total

    def _apply_reinforcement(self, assign, robots, now):
        """EXPLORE 로 빠진 자유 로봇을 at-risk in_progress task 로 재배정(동적 증원, Plan B).
        조건 ⓐ 현 인원으론 마감 미달, ⓑ 이 로봇 추가 시 구제 가능. 가장 급한 것부터 greedy.
        at-risk·구제 판정 모두 _deliverable_work 로 도착시간(이동) 반영 — 코너 이동 중 로봇이
        아직 작업 미시작인 점을 빠뜨려 과소트리거하던 버그 fix."""
        free = [rid for rid, a in assign.items()
                if not isinstance(a, dict) and rid in robots]
        if not free:
            return
        v = max(1e-3, self.allocator.max_speed)
        added = {}   # tid -> [이번 라운드 증원된 robot_id] (다음 free 판단 반영, 중복 append 회피)
        for rid in free:
            best = None
            for tid, lst in self.in_progress.items():
                t = self.detected.get(tid)
                if t is None or tid in self.done:
                    continue
                req = t.get('required_capability')   # 능력 없는 로봇은 이 task 증원 후보서 제외(allocator capable() 정합)
                if req is not None and req not in self.robot_caps.get(rid, set()):
                    continue
                dl = self._effective_deadline(t)
                if dl is None or dl < now:
                    continue
                remaining = float(t['base_duration']) - self.task_work.get(tid, 0.0)
                if remaining <= 0.0:
                    continue
                cur_ids = [r for (r, _ts) in lst] + added.get(tid, [])
                if not cur_ids:
                    continue
                tx, ty = t['position']
                if self._deliverable_work(self.robot_pos, cur_ids, tx, ty, dl, now, v) >= remaining:
                    continue                                  # ⓐ 현 인원(도착시간 반영)으로 마감 내 완료 → 증원 불필요
                if self._deliverable_work(self.robot_pos, cur_ids + [rid], tx, ty, dl, now, v) < remaining:
                    continue                                  # ⓑ 이 로봇 더해도(이동시간 포함) 못 살림
                if best is None or dl < best[0]:              # 가장 급한 task 우선
                    best = (dl, tid, t)
            if best is not None:
                _, tid, t = best
                assign[rid] = {'task_id': tid,
                               'position': [float(t['position'][0]), float(t['position'][1])],
                               'duration': float(t['base_duration']),
                               'deadline': self._effective_deadline(t)}
                added.setdefault(tid, []).append(rid)
                self.get_logger().info(
                    f'[REINFORCE] robot {rid} → in_progress task {tid} '
                    f'(n {len(self.in_progress.get(tid, []))}→{len(self.in_progress.get(tid, [])) + len(added[tid])}, '
                    f'remaining={float(t["base_duration"]) - self.task_work.get(tid, 0.0):.0f})')

    def _gather(self, participants):
        """VLM 입력 스냅샷(executor 스레드). 모인 free 로봇·발견/진행 task·부재 로봇·이미지."""
        now = self._now()
        busy = self._backstop_and_busy(now)
        robots = {r: self.robot_pos[r] for r in participants
                  if r in self.robot_pos and r not in busy}
        if not robots:
            return None
        tasks = []
        for tid, t in self.detected.items():
            if tid in self.done:
                continue
            if self._effective_deadline(t) < now:             # 마감 초과(failed) → VLM 후보 제외
                continue
            tasks.append({'id': tid, 'position': tuple(t['position']),
                          'base_duration': t['base_duration'],
                          'deadline': self._effective_deadline(t),
                          'label': t.get('label'),
                          'required_capability': t.get('required_capability'),
                          'in_progress_by': [r for (r, _) in self.in_progress.get(tid, [])]})
        explore_value = {r: float(self.frontier_count.get(r, 0)) for r in robots}
        absent = []
        for r in range(self.num_robots):
            if r not in participants:
                doing = [tid for tid, lst in self.in_progress.items()
                         for (rr, _) in lst if rr == r]
                absent.append({'robot_id': r, 'current_task_id': doing[0] if doing else None})
        return {'robots': robots, 'tasks': tasks, 'explore_value': explore_value,
                'now': now, 'battery': dict(self.battery), 'coverage': self.coverage,
                'image': self._render_image(participants, tasks), 'absent_robots': absent}

    def _vlm_worker(self, snap):
        """별 스레드 — 블로킹 VLM 호출 후 발행. executor 비차단."""
        try:
            assign = self.vlm.allocate(
                snap['robots'], snap['tasks'], snap['explore_value'], now=snap['now'],
                battery=snap['battery'], coverage=snap['coverage'], image_b64=snap['image'],
                absent_robots=snap['absent_robots'],
                counts={'remaining': len(snap['tasks']), 'done': len(self.done)})
            self._publish_assignment(assign, snap['robots'], snap['now'],
                                     use_resolver=not self._allow_coalition, tasks=snap['tasks'])
        except Exception as exc:
            self.get_logger().warn(f'[VLM] worker 예외 → 발행 생략: {exc}')
        finally:
            self._vlm_busy = False

    def _render_image(self, participants, tasks):
        """merged_map(참여 중 최대 크기) + 오버레이 → base64 PNG. 없으면 None."""
        from multi_explorer.core.vlm_image import render_state_image
        cand = [(r, self.merged_maps[r]) for r in participants if r in self.merged_maps]
        if not cand:
            return None
        _, (data, info) = max(cand, key=lambda kv: kv[1][1]['height'] * kv[1][1]['width'])
        rob = {r: (self.robot_pos[r][0], self.robot_pos[r][1], self.battery.get(r, 100.0))
               for r in participants if r in self.robot_pos}
        try:
            _, b64 = render_state_image(data, info, rob, tasks,
                                        rv_point=self.rv_point, coverage=self.coverage)
            return b64
        except Exception as exc:
            self.get_logger().warn(f'[VLM] 이미지 렌더 실패: {exc}')
            return None

    def _publish_assignment(self, assign, robots, now, use_resolver, tasks):
        """heuristic·VLM 공용: resolver(옵션)·in_progress 기록·/task_allocation 발행·[ALLOC] 로그."""
        with self._alloc_lock:
            if use_resolver:
                assign = self.resolver.resolve(assign, robots)
            # coalition: 한 task 에 N대 배정 정보만 부여. duration(base) 단축 X — 단축은
            # 로봇의 작업량 모델(present 수만큼 빨리 소진)이 처리. heuristic은 resolver 로 N=1.
            deadline_by_tid = {t['id']: t['deadline'] for t in tasks}
            # task 별 멤버 = 기존 in_progress 로봇 + 이번 신규 배정(증원 포함). present 대칭·N 산정. (Plan B)
            new_by_tid = {}
            for r, a in assign.items():
                if isinstance(a, dict) and 'task_id' in a:
                    new_by_tid.setdefault(a['task_id'], []).append(r)
            members_by_tid = {}
            for tid, newly in new_by_tid.items():
                existing = [r for (r, _) in self.in_progress.get(tid, [])]
                members_by_tid[tid] = sorted(set(existing) | set(newly))
            for a in assign.values():
                if isinstance(a, dict) and 'task_id' in a:
                    mem = members_by_tid[a['task_id']]
                    a['coalition_size'] = len(mem)
                    a['coalition_members'] = mem      # 증원 present 대칭(원↔증원 상호 인식)
                    a['progress'] = self.task_progress.get(a['task_id'], 0.0)  # 식10: 진행분 이어받기
                    if a['task_id'] in deadline_by_tid:   # 로봇이 수행 중 마감 초과 판정용(절대 sim_time)
                        a['deadline'] = deadline_by_tid[a['task_id']]
            for r, a in assign.items():
                if isinstance(a, dict) and 'task_id' in a:
                    self.in_progress.setdefault(a['task_id'], []).append((r, now))
            self.alloc_seq += 1
            seq = self.alloc_seq
            out = {'seq': seq, 'sim_time': round(now, 2), 'assignment': {}}
            for r in range(self.num_robots):
                out['assignment'][str(r)] = assign.get(r) if r in robots else None
            pm = String(); pm.data = json.dumps(out); self.alloc_pub.publish(pm)
            meta = {'seq': seq, 'num_tasks': len(tasks), 'num_robots': len(robots),
                    'deadline_mode': self.deadline_mode}
            mm = String(); mm.data = json.dumps(meta); self.meta_pub.publish(mm)
        summ = {r: (a['task_id'] if isinstance(a, dict) else a) for r, a in assign.items()}
        self.get_logger().info(
            f'[ALLOC] seq={seq} t={now:.1f} tasks={[t["id"] for t in tasks]} -> {summ}')
        self._decision_text = self._build_decision_text(summ, seq, now)
        self._publish_decision_marker()

    # ── RViz 표시: VLM/할당 결정 TEXT 마커 (맵 상단 중앙) ──
    def _build_decision_text(self, summ, seq, now):
        """RViz 상단에 띄울 결정 텍스트. VLM 모드면 로봇별 reason 포함."""
        vlm_ok = (self.alloc_mode == 'vlm' and self.vlm is not None
                  and not getattr(self.vlm, 'last_fallback', False))
        reasons = (getattr(self.vlm, 'last_reasons', {})
                   if (self.alloc_mode == 'vlm' and self.vlm) else {})
        tag = ('VLM' if vlm_ok else 'VLM/FALLBACK') if self.alloc_mode == 'vlm' else 'HEURISTIC'
        lines = [f'[{tag}]  seq={seq}  t={now:.0f}s']
        for r in sorted(summ):
            v = summ[r]
            tgt = f'T{v}' if isinstance(v, int) and not isinstance(v, bool) else 'EXPLORE'
            rsn = (reasons.get(r) or '').strip()
            if len(rsn) > 44:
                rsn = rsn[:44] + '…'
            lines.append(f'  R{r} -> {tgt}' + (f'   ({rsn})' if rsn else ''))
        return '\n'.join(lines)

    def _top_map_info(self):
        """merged_map 중 최대 크기 1장의 info(없으면 None) — 마커 배치 좌표 계산용."""
        if not self.merged_maps:
            return None
        _, info = max(self.merged_maps.values(),
                      key=lambda di: di[1]['height'] * di[1]['width'])
        return info

    def _publish_decision_marker(self):
        """현재 결정 텍스트를 맵 상단 중앙 TEXT_VIEW_FACING 마커로 발행."""
        if not self._decision_text:
            return
        info = self._top_map_info()
        if info is not None:
            px = info['origin_x'] + info['width'] * info['resolution'] / 2.0
            py = info['origin_y'] + info['height'] * info['resolution'] + 0.5  # 맵 상단 위
        else:
            px, py = 0.0, 4.0   # merged_map 미수신 시 기본 위치
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'vlm_decision'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = float(px)
        m.pose.position.y = float(py)
        m.pose.position.z = 0.5
        m.pose.orientation.w = 1.0
        m.scale.z = 0.35                                                # 글자 높이(m)
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 0.4, 1.0  # 연노랑
        m.text = self._decision_text
        arr = MarkerArray()
        arr.markers = [m]
        self.decision_pub.publish(arr)

    def _decision_timer(self):
        """늦게 붙은 RViz 도 최신 결정을 보도록 1Hz 재발행(text 있을 때만)."""
        self._publish_decision_marker()


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(TaskManagerNode())
    rclpy.shutdown()
