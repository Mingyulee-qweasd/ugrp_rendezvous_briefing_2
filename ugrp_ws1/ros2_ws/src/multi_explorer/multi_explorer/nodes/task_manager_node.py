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
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import MarkerArray
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
import numpy as np

from multi_explorer.core.task_allocator import TaskAllocator
from multi_explorer.core.conflict_resolver import ConflictResolver
from multi_explorer.simulation.scenario_loader import ScenarioLoader

ROBOT_NS = ['tb3_0', 'tb3_1', 'tb3_2']
DEFAULT_SCENARIO_CONFIG = '/ros2_ws/src/multi_explorer/config/scenario_tasks.yaml'


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__('task_manager_node')
        self.declare_parameter('num_robots', 3)
        self.declare_parameter('scenario_config', DEFAULT_SCENARIO_CONFIG)
        self.num_robots = int(self.get_parameter('num_robots').value)
        scen = self.get_parameter('scenario_config').get_parameter_value().string_value

        self.cfg = ScenarioLoader(scen).load()
        self.deadline_mode = self.cfg['deadline']['mode']
        self.allocator = TaskAllocator(num_robots=self.num_robots)
        self.allocator.configure(self.cfg)
        self.resolver = ConflictResolver()

        # 상태
        self.detected = {}        # task_id -> task dict (전체 속성 + discovery_time)
        self.done = set()         # 완료된 task_id
        self.in_progress = {}     # task_id -> (robot_id, 배정 sim_time) — 수행 중(중복배정 방지)
        self.robot_pos = {}       # rid -> (x, y)  (oracle)
        self.frontier_count = {}  # rid -> int (탐사 가치 proxy)
        self.battery = {}         # rid -> float(%)              (VLM 입력)
        self.coverage = 0.0       # 전체 커버리지 %              (VLM 입력)
        self.merged_maps = {}     # rid -> (np.int8 (h,w), info)  (VLM 이미지)
        self.rv_point = None      # 최근 랑데부 좌표 [x,y]/None   (VLM 이미지)
        self.alloc_seq = 0
        self.inprogress_timeout = 200.0  # 이보다 오래된 in_progress 는 실패로 보고 해제(backstop)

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
        self.get_logger().info(
            f'Task Manager Node 시작 — 중앙 합동 할당기 (deadline mode={self.deadline_mode})')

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
        if tid is None:
            return
        if st == 'done':
            self.done.add(tid)
            self.detected.pop(tid, None)
            self.in_progress.pop(tid, None)
        elif st == 'released':       # 로봇이 task 포기 → 재배정 가능하게 해제
            self.in_progress.pop(tid, None)

    def _rv_status_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if d.get('event') != 'complete':
            return
        participants = d.get('participants', list(range(self.num_robots)))
        self.rv_point = d.get('next_rv')   # 전체 만남이면 [x,y], 부분 만남이면 None
        self._allocate(participants)

    # ── 합동 할당 ──
    def _effective_deadline(self, t):
        if self.deadline_mode == 'from_discovery':
            return float(t.get('discovery_time', 0.0)) + float(t['deadline_from_discovery'])
        return float(t['deadline_mission_start'])

    def _allocate(self, participants):
        now = self._now()
        # [INPUTS] Phase1 수신 확인 로그 — 검증 후 제거 예정
        _batt = {r: round(b, 1) for r, b in self.battery.items()}
        self.get_logger().info(
            f'[INPUTS] batt={_batt} cov={self.coverage:.1f}% '
            f'merged={sorted(self.merged_maps)} rv={self.rv_point}')
        # backstop: 너무 오래된 in_progress(수행 실패/보고 유실)는 해제 → 재배정 가능
        for t_id in [t for t, (r, ts) in self.in_progress.items()
                     if now - ts > self.inprogress_timeout]:
            self.in_progress.pop(t_id, None)
        busy = {r for (r, ts) in self.in_progress.values()}

        # idle 로봇만 배정 대상 (수행 중 로봇 제외)
        robots = {r: self.robot_pos[r] for r in participants
                  if r in self.robot_pos and r not in busy}
        if not robots:
            return  # 배정 가능한 idle 로봇 없음
        tasks = []
        for tid, t in self.detected.items():
            if tid in self.done or tid in self.in_progress:   # 완료/수행중 제외
                continue
            tasks.append({'id': tid,
                          'position': tuple(t['position']),
                          'base_duration': t['base_duration'],
                          'deadline': self._effective_deadline(t)})
        explore_value = {r: float(self.frontier_count.get(r, 0)) for r in robots}

        assign = self.allocator.allocate(robots, tasks, explore_value, now=now)
        assign = self.resolver.resolve(assign, robots)
        # 새로 배정된 task 를 in_progress 로 기록 (중복 배정 방지)
        for r, a in assign.items():
            if isinstance(a, dict) and 'task_id' in a:
                self.in_progress[a['task_id']] = (r, now)

        self.alloc_seq += 1
        out = {'seq': self.alloc_seq, 'sim_time': round(now, 2), 'assignment': {}}
        for r in range(self.num_robots):
            out['assignment'][str(r)] = assign.get(r) if r in robots else None
        pm = String(); pm.data = json.dumps(out); self.alloc_pub.publish(pm)

        meta = {'seq': self.alloc_seq, 'fallback_tier': 1,
                'num_tasks': len(tasks), 'num_robots': len(robots),
                'deadline_mode': self.deadline_mode}
        mm = String(); mm.data = json.dumps(meta); self.meta_pub.publish(mm)

        summ = {r: (a['task_id'] if isinstance(a, dict) else a) for r, a in assign.items()}
        self.get_logger().info(
            f'[ALLOC] seq={self.alloc_seq} t={now:.1f} '
            f'tasks={[t["id"] for t in tasks]} explore_val={explore_value} -> {summ}')


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(TaskManagerNode())
    rclpy.shutdown()
