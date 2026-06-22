"""
nodes/robot_agent_node.py

[Phase 1 Oracle 가정]
시뮬레이션 환경이므로 시뮬레이터가 publish하는 /oracle_pose/<ns>(PoseStamped,
frame_id=map) 는 ground-truth. allocation·평가 모두 이 GT pose 기반으로 동작.
통신 단절 framing 은 shared_map 교환에만 적용.

Decentralized 로봇 에이전트 노드.
각 로봇 1대당 1개 실행. 독립적으로 탐색하며,
proximity/랑데뷰 시 만난 로봇들과 맵 교환 + K-means 재분배.

맵 합성: 자체 map_merger.py 사용 (origin 기반 정확한 합성)
Nav2 costmap: slam_toolbox raw map 기반
Frontier 탐색: local_map 기반
K-means 영역 분배: merged_map 기반
"""
#!/usr/bin/env python3
import rclpy
import rclpy.time
import rclpy.duration
import time as _time
import math
import json
import numpy as np
from rclpy.node import Node
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid, Path, MapMetaData
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from std_msgs.msg import String, Bool, Float32
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from action_msgs.msg import GoalStatus

from multi_explorer.core.exploration_planner import ExplorationPlanner
from multi_explorer.core.rendezvous_manager import RendezvousManager
from multi_explorer.core.task_allocator import feasible_alone, rz_decide
from multi_explorer.perception.frontier_detector import FrontierDetector
from multi_explorer.perception.map_merger import MapMerger
from multi_explorer.planning.astar_planner import astar
from multi_explorer.planning.path_utils import grid_path_to_world, path_length
from multi_explorer.simulation.scenario_loader import ScenarioLoader

COMM_RANGE = 3.0
PLAN_PERIOD = 3.0
BLACKLIST_TTL = 30.0
BLACKLIST_RADIUS = 0.6     # 막힌 목표 주변 이 반경(m) 내 frontier 일시 제외 (TTL 만료 후 재시도).
FMARKER_REFRESH = 2.0      # 이동 중 frontier 마커 재계산·재발행 주기(s) — peer 병합 stale 제거
RENDEZVOUS_PERIOD = 40.0   # EXPLORE 탐사 지속 시간(초). 경과 시 각 robot 이 자율적으로 RENDEZVOUS 진입. (rz3 정렬: 참여 균형값)
TRAVEL_WINDOW = 100.0       # RENDEZVOUS 이동+대기 최대 시간(초). 초과 시 도착한 로봇끼리 정리 후 복귀. (rz3 정렬)
MERGE_PERIOD = 2.0
STUCK_DIST = 0.3     # 이동량 기반 stuck 판정 — 이 거리(m) 미만 이동이
STUCK_TIME = 15.0    # 이 시간(sim sec) 지속되면 stuck (DWB progress_checker 10s 보다 길게 → DWB 자체 복구 먼저). (12 실험: STUCK 2.5배↑·5/5 깨짐 → 15 복귀)
ROBOT_INFLATE_CELLS = 2  # A* 도달성 판정용 장애물 팽창(셀) ≈ 로봇 반경. 로봇 폭보다 좁은 틈 배제.
SPIN_DURATION = 8.0  # cluster_center 도착 후 360° spin 지속 시간 (sec).
                     # angular.z=1.0 rad/s 면 8s ≈ 458° (한 바퀴 + 여유).
SPIN_ANGULAR_Z = 1.0 # cluster_center 도착 후 spin 각속도 (rad/s).
ESCAPE_DURATION = 4.0   # STUCK 시 벽 탈출 후진+회전 지속 (sec) — Nav2 recovery 미작동 대비. (벽에서 확실히 떼어내려 2→4)
ESCAPE_VX = -0.18       # 탈출 후진 속도 (m/s, vx_min=-0.26 이내). 후진거리 ≈0.24m→0.72m (-0.12→-0.18).
ESCAPE_WZ = 0.6         # 탈출 회전 (rad/s) — 방향 틀어 다른 경로 유도.

# Task allocation
TASK_ARRIVE_DIST = 1.0    # task 도착 판정 거리 (m) — 랑데부 도착 기준과 동일
GATHER_RADIUS = 1.5       # [강화] 전원이 rv 좌표 반경 이내 집결해야 완료 판정(m). 서로 최대 2·R=3m=COMM_RANGE
                          # 라 전 쌍 맵교환 보장. 작을수록 빡빡(crowding↑·집결실패↑). 실패 시 ① TRAVEL_WINDOW 안전판.
TASK_NAV_TIMEOUT = 60.0   # EXECUTE_TASK 의 nav goal 무응답 시 cancel→재발사 (sim sec)
TASK_EXEC_BUDGET = 150.0  # EXECUTE_TASK 총 예산 초과 시 task 포기 → EXPLORE (sim sec)
ALLOC_WAIT = 45.0         # WAIT_ALLOC: 랑데부 후 /task_allocation 대기 상한 (sim sec). VLM latency(~26s)+여유. 초과 시 EXPLORE

# RViz 시각화 — 로봇별 구분 색 (frontier·rendezvous 마커 공용). robot_id 로 인덱싱.
ROBOT_COLORS = [(0.9, 0.1, 0.1), (0.1, 0.8, 0.2), (0.2, 0.4, 1.0), (0.6, 0.2, 0.8)]  # tb3_0 빨강 / 1 초록 / 2 파랑 / 3 보라

# Spawn pose offset 은 sim/Gazebo 둘 다 single `map` world frame 을 쓰므로 불필요.
# slam_toolbox 가 publish 하는 `/{ns}/map` 의 origin 은 이미 world 좌표.
# 진단 결과: `tf2_echo map tb3_*/base_footprint` 가 sim 의 ROBOT_STARTS 와 일치.


class RobotAgentNode(Node):
    def __init__(self):
        super().__init__('robot_agent_node')

        self.declare_parameter('robot_id', 0)
        self.declare_parameter('robot_ns', 'tb3_0')
        self.declare_parameter('num_robots', 4)
        # string 으로 선언 — LaunchConfiguration 이 항상 string substitution 이므로
        # int default 로 선언하면 런타임에 타입 충돌 발생
        self.declare_parameter('kmeans_seed', '42')

        self.robot_id = self.get_parameter('robot_id').value
        self.ns = self.get_parameter('robot_ns').value
        self.num_robots = self.get_parameter('num_robots').value
        self.kmeans_seed = int(self.get_parameter('kmeans_seed').value)
        self.all_ns = [f'tb3_{i}' for i in range(self.num_robots)]

        # 시나리오 config — coalition 완료모델 파라미터(식12 정합) + 랑데부 위험계수 γ(식9).
        # 파일 없으면 ScenarioLoader 내장 기본값. launch 미전달 시에도 기본 경로로 로드됨.
        self.declare_parameter('scenario_config',
                               '/ros2_ws/src/multi_explorer/config/scenario_tasks.yaml')
        _cfg = ScenarioLoader(
            self.get_parameter('scenario_config').get_parameter_value().string_value).load()
        _co = _cfg.get('coalition', {})
        self.coalition_r = float(_co.get('r', 0.5))        # T(n)=base·r^(n-1) — allocator 예측과 동일
        self.coalition_min = float(_co.get('min_duration', 0.5))  # 완료시간 하한
        self._rv_gamma = float(_cfg.get('rendezvous', {}).get('gamma', 0.5))
        self._max_speed = float(_cfg.get('robots', {}).get('max_speed', 0.26))  # 거리→시간 환산(feasibility)
        self._deadline_mode = _cfg.get('deadline', {}).get('mode', 'mission_start')  # 발견시점 단독수행 판단용
        self._expected_task_len = float(_cfg.get('cost', {}).get('expected_task_length', 60.0))  # 참조 eV(rzDecide)
        # 이 로봇의 능력 집합(scenario robots.list). 정의 없으면 None=능력모델 미사용(전부 가능) → 하위호환.
        _rlist = _cfg.get('robots', {}).get('list', [])
        _my = next((r for r in _rlist if r.get('id') == self.robot_id), None)
        self.my_caps = set(_my['capability_set']) if (_my and 'capability_set' in _my) else None

        # ── 상태 ──
        self.state = 'INIT_SCAN'
        self.init_scan_start = self.get_clock().now()
        self._exploration_done = False   # /exploration_done 수신 시 True → 정지·FSM 중단
        self._battery_dead = False        # /{ns}/battery ≤ 0 수신 시 True → 정지·FSM 중단
        self._wait_alloc_start = None     # WAIT_ALLOC 진입 시각 (할당 대기 타임아웃용)
        self.coalition_peers = []         # 같은 task 받은 다른 로봇 (작업량 모델 present 카운트)
        self._task_work = 0.0             # PERFORM 누적 작업량 (present×dt). base 도달 시 완료
        self._progress_pub_t = None       # Plan B: 진행분 발행 throttle
        self._perform_last_t = None       # 작업량 누적 마지막 tick 시각

        # 자기 로컬맵 (slam_toolbox)
        self.local_map = None
        self.local_info = None

        # merged 맵 (자체 map_merger로 합성)
        self.merged_map = None
        self.merged_info = None

        # 다른 로봇으로부터 수신한 맵 저장소
        self.received_maps = {}  # {robot_id: {'data': np.ndarray, 'info': dict}}

        # 다른 로봇 위치
        self.other_positions = {}
        self.my_x, self.my_y = 0.0, 0.0

        # GT oracle pose (모든 로봇). 미수신 시 None — TF fallback.
        self.oracle_poses = [None] * self.num_robots  # [(x, y, yaw), ...]
        self._yaw_warned = False

        # 탐색 로직
        self.planner = ExplorationPlanner(num_robots=self.num_robots, seed=self.kmeans_seed)
        self.frontier_detector = FrontierDetector()
        self.merger = MapMerger()
        self.rv_manager = RendezvousManager(gamma=self._rv_gamma)
        self.zone_cells = set()
        self.navigating = False
        self.nav_start_time = None   # nav goal 발사 시각 (stuck 은 이동량 기반으로 판정)
        self.current_goal = None
        self._goal_handle = None
        self._nav_seq = 0
        self.failed_goals = {}
        self.visited = []
        self.trajectory = []
        self.astar_path = []
        self.current_frontiers = []
        self._fmarker_t = None            # frontier 마커 재발행 throttle (이동 중 stale 제거)
        # 이동량 기반 stuck 감지 — 마지막으로 STUCK_DIST 이상 이동한 위치/시각(체크포인트).
        self._progress_pos = None
        self._progress_time = None

        # 랑데뷰
        self.rv_start_time = self.get_clock().now()
        self.rv_target = None
        self.rv_arrived = False     # 랑데뷰 지점 도착 여부 (도착 후 통신 시간 대기용)
        self.rv_arrived_time = None # 도착 시각 (통신 시간 만료 판단용)
        self.next_rv_trigger_sec = None  # 다음 RENDEZVOUS 자율 진입 절대 시각(sim sec). _enter_rendezvous 에서 설정.
        self.last_cluster_centers = []  # 최근 cluster_info 의 centers (fallback 용)
        self.last_cluster_sizes = []
        # [문제 3] robot_id 별 최근 K-means center. 부분 만남 시 불참 robot 구역(center-Voronoi)
        # 제외용. 항목별 갱신하여 불참 robot 의 center 는 유지(절단 없는 정확한 제외).
        self.last_centers_by_robot = {}
        # 다음 랑데부 위치 — 전체 만남 (participants == num_robots) 시점에 leader 가
        # 계산해 cluster_info JSON 의 `next_rv` 로 broadcast. 모든 robot 이 그 시점에
        # 동일 값 보관 → 통신 단절 중에도 같은 점으로 모일 수 있음.
        # bootstrap: 첫 랑데뷰 목표 = 스폰 군집 위치. 첫 전체 만남서 실제값으로 갱신.
        # 주의: 현재 맵(turtlebot3_house2)에선 world (0,0)이 벽 옆이라 도달불가(RENDEZVOUS STUCK).
        # (0,0)=원점=스폰중심 가정은 다른 맵(e7_1, origin -25,-25) 잔재. 실제 스폰중심
        # (≈ROBOT_STARTS 평균 (0.25,0.4) — free·여유 확보)을 부트스트랩 목표로 쓴다.
        self.next_rv_point = (0.25, 0.4)
        self._rv_stuck_count = 0   # RENDEZVOUS 연속 STUCK 카운터(도달불가 rv점 조기 포기용)

        # 맵 교환 관련
        self.in_comm_robots = set()

        # ── Task allocation (랑데부에서 /task_allocation 수신) ──
        self.my_task_id = None
        self.task_position = None
        self.task_duration = 0.0
        self.task_deadline = None        # 현재 task 절대 마감 sim_time(없으면 None) — 수행 중 초과 시 포기
        self.perform_end_time = None     # PERFORM_TASK 종료 sim time
        self.alloc_seq_seen = -1         # 중복 할당 메시지 무시용
        self._rv_event_seq = 0           # leader 의 /rendezvous_status seq
        self.task_exec_start = None      # EXECUTE_TASK 시작 시각 (예산 측정)
        self._task_progress0 = 0.0       # 할당/claim 시 이어받는 진행분(work units, budget-abandon 보존)
        self._coal_log_t = None          # [COALITION] 가시화 로그 throttle

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ── 구독 ──
        # local_map: SLAM(/tb3_X/map) 대신 virtual_simulator 가 publish 하는
        # /oracle_local_map/tb3_X 사용 (origin 자체가 GT). drift 제거.
        self.map_sub = self.create_subscription(
            OccupancyGrid, f'/oracle_local_map/{self.ns}', self._local_map_cb, 10)

        self.shared_map_subs = {}
        for i in range(self.num_robots):
            if i == self.robot_id:
                continue
            other_ns = self.all_ns[i]
            sub = self.create_subscription(
                OccupancyGrid, f'/{other_ns}/shared_map',
                lambda msg, rid=i: self._received_shared_map_cb(msg, rid), 10)
            self.shared_map_subs[i] = sub

        self.rv_sub = self.create_subscription(
            Bool, '/rendezvous_command', self._rv_command_cb, 10)
        self.kmeans_sub = self.create_subscription(
            String, '/kmeans_assignment', self._kmeans_assignment_cb, 10)
        # 할당 결과 수신 (task_manager → 위치·duration 포함). GT(/world_tasks·
        # /task_markers)는 구독하지 않음 — 미발견 task 를 로봇이 알면 안 됨.
        self.task_alloc_sub = self.create_subscription(
            String, '/task_allocation', self._task_allocation_cb, 10)
        # 탐사 종료 신호 (visualizer: coverage≥95% + 전 task done/failed) → 정지
        self.exp_done_sub = self.create_subscription(
            Bool, '/exploration_done', self._exploration_done_cb, 10)
        # 자기 배터리 (sim 발행) → 0 이하면 정지
        self.battery_sub = self.create_subscription(
            Float32, f'/{self.ns}/battery', self._battery_cb, 10)
        # 협동 완료 감지 — 다른 로봇이 내가 하던 task 를 끝내면 나도 정지
        self.create_subscription(String, '/task_status', self._peer_done_cb, 10)
        # 발견(sim 발행) — 내가 발견한 task 1건. EXPLORE 중 혼자 마감 내 가능하면 즉시 단독수행
        # 선점(식10 = 발견 시점 판단). 불가하면 무시 → 랑데부서 식(12) 배정(coalition 가능).
        self.create_subscription(
            String, f'/{self.ns}/detected_tasks', self._on_detect_cb, 10)

        # GT oracle pose 구독 — 모든 로봇 (자기 포함). frame_id='map'.
        # 통신 단절 framing 적용 대상 아님 (shared_map 만 적용).
        for i in range(self.num_robots):
            ns_i = f'tb3_{i}'
            self.create_subscription(
                PoseStamped, f'/oracle_pose/{ns_i}',
                lambda msg, idx=i: self._oracle_pose_cb(msg, idx), 10)

        # ── 퍼블리셔 ──
        self.shared_map_pub = self.create_publisher(
            OccupancyGrid, f'/{self.ns}/shared_map', 10)
        self.kmeans_pub = self.create_publisher(
            String, '/kmeans_assignment', 10)

        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE)
        self.merged_map_pub = self.create_publisher(
            OccupancyGrid, f'/{self.ns}/merged_map', map_qos)

        self.state_pub = self.create_publisher(String, f'/{self.ns}/agent_state', 10)
        self.cluster_pub = self.create_publisher(String, f'/{self.ns}/cluster_info', 10)
        self.path_pub = self.create_publisher(Path, f'/visited_path/{self.ns}', 10)
        self.frontier_pub = self.create_publisher(MarkerArray, f'/{self.ns}/frontiers', 10)
        self.rv_marker_pub = self.create_publisher(Marker, f'/{self.ns}/rendezvous_marker', 10)
        self.astar_pub = self.create_publisher(Path, f'/{self.ns}/astar_path', 10)
        # task 완료 보고 / 랑데부 완료 신호(leader 만 실제 발행)
        self.task_status_pub = self.create_publisher(String, '/task_status', 10)
        self.rv_status_pub = self.create_publisher(String, '/rendezvous_status', 10)

        # cluster_center 도착 후 360° spin 용 cmd_vel publisher.
        # Nav2 가 cmd_vel 을 publish 하는 동안 동시 publish 하면 충돌하므로,
        # nav goal 종료(_goal_result_cb 도착 분기) 이후에만 spin tick 이 publish.
        self.cmd_vel_pub = self.create_publisher(Twist, f'/{self.ns}/cmd_vel', 10)
        self._current_nav_reason = None  # 마지막 _navigate_to 의 reason 보관
        self._spin_end_time = None       # spin 종료 sim time. None 이면 spin 비활성.
        self._escape_end_time = None     # 벽 탈출(후진+회전) 종료 sim time. None 이면 비활성.
        self._escape_then = None         # 탈출 후 행동 ('rendezvous'|'explore'|None).

        self.nav_client = ActionClient(self, NavigateToPose, f'/{self.ns}/navigate_to_pose')
        # 식(9) 선택 경로(p_m/p_k) 추종용 — 단일 goal 대신 웨이포인트 시퀀스 추종.
        self.nav_poses_client = ActionClient(
            self, NavigateThroughPoses, f'/{self.ns}/navigate_through_poses')

        # ── 타이머 ──
        self.create_timer(0.5, self._tick)
        self.create_timer(PLAN_PERIOD, self._plan)
        self.create_timer(1.0, self._monitor_comm)
        self.create_timer(1.0, self._sample_trajectory)
        self.create_timer(5.0, self._publish_shared_map)
        self.create_timer(MERGE_PERIOD, self._do_merge)
        self.create_timer(0.1, self._spin_tick)

        self.get_logger().info(f'Robot Agent [{self.ns}] (ID={self.robot_id}) 시작')

    # ══════════════════════════════════════════════════════════
    # 콜백
    # ══════════════════════════════════════════════════════════

    def _local_map_cb(self, msg: OccupancyGrid):
        h, w = msg.info.height, msg.info.width
        self.local_info = msg.info
        self.local_map = np.array(msg.data, dtype=np.int8).reshape((h, w))
        if self.merged_map is None:
            self.merged_map = self.local_map.copy()
            self.merged_info = msg.info

    def _received_shared_map_cb(self, msg: OccupancyGrid, sender_id: int):
        if sender_id not in self.in_comm_robots:
            return

        h, w = msg.info.height, msg.info.width
        data = np.array(msg.data, dtype=np.int8).reshape((h, w))
        # sender map 의 origin 은 이미 공통 world frame 좌표 (slam_toolbox 가 single
        # `map` frame 에 publish, `tf2_echo map tb3_*/base_footprint` 가 sim world 좌표와
        # 일치). spawn 차이만큼 offset 적용하면 오히려 잘못된 평행이동.
        info = {
            'height': h, 'width': w,
            'resolution': msg.info.resolution,
            'origin_x': msg.info.origin.position.x,
            'origin_y': msg.info.origin.position.y,
        }
        self.received_maps[sender_id] = {'data': data, 'info': info}
        self.get_logger().info(f'[{self.ns}] tb3_{sender_id}의 맵 수신 ({w}x{h})')
        # [문제 1] 맵 저장·합성은 상시. K-means(zone 재분배)는 RENDEZVOUS tick 의
        # 종료 분기에서만(_run_kmeans_and_assign) 실행 — 여기서는 트리거하지 않는다.

    def _rv_command_cb(self, msg: Bool):
        # coordinator 는 더 이상 발행하지 않음 — 수동 트리거(ros2 topic pub)용으로만 유지.
        if not msg.data:
            return
        self._enter_rendezvous()

    def _enter_rendezvous(self, initial=False):
        """INIT_SCAN/EXPLORE → RENDEZVOUS 진입. 다음 트리거 시각을 스스로 계산(자율 동기화).
        이미 RENDEZVOUS 면 무시(중복 진입 방지)."""
        if self.state == 'RENDEZVOUS':
            return
        self.state = 'RENDEZVOUS'
        self.rv_start_time = self.get_clock().now()
        self.rv_arrived = False
        self.rv_arrived_time = None
        self._rv_stuck_count = 0    # 새 랑데부 시도마다 STUCK 카운터 리셋
        # 진행 중 spin 강제 종료 + 정지 1회 — spin cmd_vel 과 랑데뷰 Nav 동시 발행 충돌 방지.
        if self._spin_end_time is not None:
            self._spin_end_time = None
            self.cmd_vel_pub.publish(Twist())
        # 다음 자율 트리거 시각(모든 robot 동일 기준 → 동기화). 초기 부트스트랩은
        # 이동 없이 즉시 만나므로 TRAVEL_WINDOW 제외.
        now_sec = self.rv_start_time.nanoseconds / 1e9
        period = RENDEZVOUS_PERIOD if initial else (TRAVEL_WINDOW + RENDEZVOUS_PERIOD)
        self.next_rv_trigger_sec = now_sec + period
        sm = String()
        sm.data = 'RENDEZVOUS'
        self.state_pub.publish(sm)
        # 합의된 next_rv_point 로 이동 (bootstrap (0,0) 포함 — 항상 not None).
        if self.next_rv_point is not None:
            self._cancel_goal()
            self.rv_target = self.next_rv_point
            self._navigate_rendezvous_with_policy(self.next_rv_point)
        self.get_logger().info(
            f'[{self.ns}] → RENDEZVOUS (target={self.next_rv_point}, next_trigger=+{period:.0f}s)')

    def _to_explore(self):
        """RENDEZVOUS → EXPLORE 복귀. next_rv_trigger_sec 은 _enter_rendezvous 에서 설정됨."""
        self._cancel_goal()            # 이동 중이던 rv 목표 즉시 취소 (안 하면 계속 주행)
        self.state = 'EXPLORE'
        self.rv_target = None
        self.rv_arrived = False
        self.rv_arrived_time = None
        sm = String()
        sm.data = 'EXPLORE'
        self.state_pub.publish(sm)

    def _enter_wait_alloc(self):
        """랑데부 후 /task_allocation 올 때까지 정지 대기(WAIT_ALLOC). _task_allocation_cb 가 해소."""
        self._cancel_goal()
        self.state = 'WAIT_ALLOC'
        self._wait_alloc_start = self.get_clock().now()
        self.rv_target = None
        self.rv_arrived = False
        self.rv_arrived_time = None

    def _peer_near(self, pid, pos):
        """coalition peer pid 가 pos 반경 TASK_ARRIVE_DIST 안인지 (oracle_poses GT 기반)."""
        if not (0 <= pid < len(self.oracle_poses)) or self.oracle_poses[pid] is None:
            return False
        op = self.oracle_poses[pid]
        return math.hypot(op[0] - pos[0], op[1] - pos[1]) < TASK_ARRIVE_DIST

    def _abandon_if_expired(self):
        """이동/수행 중 task 마감(deadline) 초과 시 포기 → released 보고 → EXPLORE. True=포기함."""
        if self.task_deadline is None:
            return False
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if now_sec <= self.task_deadline:
            return False
        rs = String()
        rs.data = json.dumps({'task_id': self.my_task_id, 'robot_id': int(self.robot_id),
                              'status': 'released', 'sim_time': now_sec})
        self.task_status_pub.publish(rs)
        self.get_logger().info(
            f'[{self.ns}] [TASK_EXPIRED] task {self.my_task_id} 마감 초과(빨강) → 포기 EXPLORE')
        self._cancel_goal()
        self.my_task_id = None
        self.task_position = None
        self.task_deadline = None
        self.state = 'EXPLORE'
        return True

    def _peer_done_cb(self, msg):
        """다른 로봇이 내가 수행 중인 task 를 완료하면 나도 정지(중복 작업 방지)."""
        if self.state != 'PERFORM_TASK':
            return
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if (d.get('status') == 'done' and d.get('task_id') == self.my_task_id
                and int(d.get('robot_id', -1)) != self.robot_id):
            self.get_logger().info(
                f'[{self.ns}] task {self.my_task_id} 타 로봇 완료 → 정지 EXPLORE')
            self.my_task_id = None
            self.task_position = None
            self.state = 'EXPLORE'

    def _kmeans_assignment_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            leader = data['leader']
            if leader == self.robot_id:
                return
            participants = data['participants']
            if self.robot_id not in participants:
                return
            if leader not in self.in_comm_robots:
                return
            centers = [tuple(c) for c in data['centers']]
            # [문제 3] 부분 만남 제외용 — 참여 robot 의 center 를 robot_id 별로 보관(불참 center 유지).
            for idx, pid in enumerate(participants):
                if idx < len(centers):
                    self.last_centers_by_robot[pid] = centers[idx]
            sizes = data.get('sizes', [])
            zones_data = data.get('zones', {})
            my_idx = participants.index(self.robot_id)
            my_zone_key = str(self.robot_id)
            if my_zone_key in zones_data:
                self.zone_cells = set(tuple(cell) for cell in zones_data[my_zone_key])
            if my_idx < len(centers):
                self.planner.cluster_centers[self.robot_id] = centers[my_idx]
            # 랑데뷰 가중 중심 계산용으로 cluster_info 통째 보관
            self.last_cluster_centers = centers
            self.last_cluster_sizes = sizes
            # 전체 만남 cycle 일 때만 leader 가 next_rv 를 채워 broadcast.
            # 그 외 cycle 에서는 next_rv 변경 X (마지막 전체 만남의 값 유지).
            if 'next_rv' in data and len(participants) == self.num_robots:
                rv = data['next_rv']
                self.next_rv_point = (float(rv[0]), float(rv[1]))
            self.get_logger().info(
                f'[{self.ns}] K-means 할당 수신 (leader=tb3_{leader}, 내 영역: {len(self.zone_cells)}셀)')
        except Exception as e:
            self.get_logger().warn(f'[{self.ns}] K-means 할당 파싱 실패: {e}')

    def _oracle_pose_cb(self, msg: PoseStamped, idx: int):
        q = msg.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        self.oracle_poses[idx] = (msg.pose.position.x, msg.pose.position.y, yaw)

    def _task_allocation_cb(self, msg: String):
        """task_manager 의 합동 할당 결과 수신. 내가 task 를 받으면 EXECUTE_TASK 진입."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        seq = data.get('seq', 0)
        if seq <= self.alloc_seq_seen:
            return
        self.alloc_seq_seen = seq
        # 이미 task 수행 중이면 어떤 재할당도 무시 — 내 task/완료보고 보존.
        # (재할당이 잦은 환경에서 수행 중 robot 이 새 ALLOC 의 assignment 에서
        #  빠지면(None) 아래 else 가 my_task_id 를 지워 완료보고가 task_id=None 으로
        #  깨지고 sim 이 완료를 기록 못 하는 것을 막는다.)
        if self.state in ('EXECUTE_TASK', 'PERFORM_TASK'):
            # 수행 중 재배정은 무시하되, 내 task 에 '증원' 로봇이 붙으면 coalition_peers 만
            # 합집합 갱신(present↑→작업률↑). my_task_id·state·target·진행분 보존. (Plan B)
            if self.my_task_id is not None:
                asg = data.get('assignment', {})
                new_peers = [int(k) for k, v in asg.items()
                             if int(k) != self.robot_id and isinstance(v, dict)
                             and v.get('task_id') == self.my_task_id]
                if new_peers:
                    self.coalition_peers = sorted(set(self.coalition_peers) | set(new_peers))
            return
        a = data.get('assignment', {}).get(str(self.robot_id))
        if isinstance(a, dict) and 'task_id' in a:
            self.my_task_id = a['task_id']
            self.task_position = (float(a['position'][0]), float(a['position'][1]))
            self.task_duration = float(a.get('duration', 10.0))
            self._task_progress0 = float(a.get('progress', 0.0))  # 식10: 이어받는 진행분(work)
            self.task_deadline = a.get('deadline')   # 절대 sim_time; 매 할당 갱신(stale 방지)
            # coalition peers = task 전체 멤버(기존 수행 로봇 + 신규). task_manager 가
            # coalition_members 로 내려주면(증원 포함) 그걸 쓰고, 없으면 assignment 스캔 폴백.
            members = a.get('coalition_members')
            if members is not None:
                self.coalition_peers = [int(m) for m in members if int(m) != self.robot_id]
            else:
                asg = data.get('assignment', {})   # 같은 task 받은 다른 로봇 = coalition peers
                self.coalition_peers = [int(k) for k, v in asg.items()
                                        if int(k) != self.robot_id and isinstance(v, dict)
                                        and v.get('task_id') == self.my_task_id]
            self._cancel_goal()
            self.state = 'EXECUTE_TASK'
            self.task_exec_start = self.get_clock().now()
            self._navigate_to(self.task_position, reason='task')
            self.get_logger().info(
                f'[{self.ns}] [TASK_ASSIGN] seq={seq} task {self.my_task_id} → EXECUTE_TASK '
                f'target=({self.task_position[0]:.2f},{self.task_position[1]:.2f})')
        else:
            # 'EXPLORE' 또는 None → task 없음
            self.my_task_id = None
            if self.state == 'WAIT_ALLOC':   # 할당 대기 중이었으면 이제 탐사로
                self._to_explore()

    def _on_detect_cb(self, msg):
        """sim 이 발행한 '내가 발견한 task' 1건 (식10 = 발견 시점 판단).
        EXPLORE 중이고 혼자 마감 내 수행 가능하면 즉시 단독수행을 선점(claim)한다.
        불가하면 무시 → 랑데부서 식(12) 배정(coalition 가능)."""
        if self.state != 'EXPLORE' or self.my_task_id is not None:
            return
        try:
            t = json.loads(msg.data)
        except Exception:
            return
        tid = t.get('id')
        if tid is None or 'position' not in t or 'base_duration' not in t:
            return
        req = t.get('required_capability')   # 필요 능력 없으면 solo 자가수행 불가 → 랑데부로 미뤄
        if req is not None and self.my_caps is not None and req not in self.my_caps:
            return                            #   allocator 가 능력 맞는 로봇에 배정(coalition 가능)
        self._update_my_pose()
        # 참조식 rz_decide(크기 기반): task 가 eV 보다 충분히 크면 랑데부로 미뤄 coalition, 작으면 혼자.
        # (capability 게이트는 위에서 이미 통과 — 능력 있는 로봇만 여기 옴. 마감 dl 은 결정에 안 씀.)
        rv = self.next_rv_point
        if rv is not None and rz_decide((self.my_x, self.my_y), rv,
                                        float(t['base_duration']), self._max_speed,
                                        self._expected_task_len):
            return   # 큰 task → 랑데부로 미룸 → 식12 coalition 배정
        dl = self._effective_deadline(t)
        # self-claim → 단독수행 (기존 EXECUTE_TASK→PERFORM→done 경로 재사용)
        self.my_task_id = tid
        self.task_position = (float(t['position'][0]), float(t['position'][1]))
        self.task_duration = float(t['base_duration'])
        self.task_deadline = dl
        self.coalition_peers = []
        self._task_progress0 = 0.0
        cs = String()
        cs.data = json.dumps({'task_id': tid, 'robot_id': int(self.robot_id),
                              'status': 'claimed',
                              'sim_time': self.get_clock().now().nanoseconds / 1e9})
        self.task_status_pub.publish(cs)
        self._cancel_goal()
        self.state = 'EXECUTE_TASK'
        self.task_exec_start = self.get_clock().now()
        self._navigate_to(self.task_position, reason='task')
        self.get_logger().info(
            f'[{self.ns}] [DETECT_SOLO] task {tid} 발견 → 단독수행 가능 → EXECUTE '
            f'(target=({self.task_position[0]:.2f},{self.task_position[1]:.2f}), 마감={dl})')

    def _effective_deadline(self, t):
        """발견 payload 의 마감을 절대 sim-time 으로 환산. deadline.mode 따름.
        None = 마감 시계가 아직 안 돎(=시간 압박 없음 → feasible_alone 이 True 처리)."""
        if self._deadline_mode == 'from_discovery':
            dt, dfd = t.get('discovery_time'), t.get('deadline_from_discovery')
            return None if (dt is None or dfd is None) else float(dt) + float(dfd)
        dms = t.get('deadline_mission_start')
        return float(dms) if dms is not None else None

    # ══════════════════════════════════════════════════════════
    # 자체 맵 합성 (map_merger.py)
    # ══════════════════════════════════════════════════════════

    def _do_merge(self):
        if self.local_map is None or self.local_info is None:
            return

        # 자기 local_map 도 GT 보정 origin 사용 — 수신 맵과 같은 frame 정렬 보장.
        corrected, ok = self._gt_corrected_info(self.local_info)
        if not ok:
            return  # oracle 미수신 시 merge 보류
        my_map_dict = {
            'data': self.local_map,
            'info': corrected,
        }
        local_maps = [my_map_dict]
        for rid, rmap in self.received_maps.items():
            # received_maps 의 info 는 송신 측에서 이미 GT 보정됐다고 신뢰
            local_maps.append(rmap)

        ref_info = self._compute_ref_info(local_maps)
        merged = self.merger.merge(local_maps, ref_info)
        self.merged_map = merged

        # merged_info를 MapMetaData로 저장
        mi = MapMetaData()
        mi.height = ref_info['height']
        mi.width = ref_info['width']
        mi.resolution = ref_info['resolution']
        mi.origin.position.x = ref_info['origin_x']
        mi.origin.position.y = ref_info['origin_y']
        self.merged_info = mi

        self._publish_merged_map()

    def _compute_ref_info(self, local_maps):
        min_x, min_y = float('inf'), float('inf')
        max_x, max_y = float('-inf'), float('-inf')
        res = None
        for lm in local_maps:
            if lm is None:
                continue
            info = lm['info']
            if res is None:
                res = info['resolution']
            ox, oy = info['origin_x'], info['origin_y']
            max_x = max(max_x, ox + info['width'] * info['resolution'])
            max_y = max(max_y, oy + info['height'] * info['resolution'])
            min_x = min(min_x, ox)
            min_y = min(min_y, oy)
        if res is None:
            res = 0.05
        width = int(np.ceil((max_x - min_x) / res))
        height = int(np.ceil((max_y - min_y) / res))
        return {
            'height': height, 'width': width, 'resolution': res,
            'origin_x': min_x, 'origin_y': min_y,
        }

    def _publish_merged_map(self):
        if self.merged_map is None or self.merged_info is None:
            return
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info = self.merged_info
        msg.data = self.merged_map.flatten().tolist()
        self.merged_map_pub.publish(msg)

    def _gt_corrected_info(self, info):
        """oracle_local_map info → 그대로 dict 화. (info_dict, ok) 반환.

        oracle_local_map (virtual_simulator publish) 은 origin 자체가 GT 라
        translation drift 보정 불필요. 단, oracle_pose 자체 sanity 용으로
        TF yaw 와의 drift 가 0.05 rad 초과 시 1회 경고 (정상 시뮬에서는 거의
        발생 안 함). TF 미수신은 경고 skip 일 뿐 보정 결과에는 영향 없음.
        """
        op = self.oracle_poses[self.robot_id]
        if op is None:
            return None, False
        try:
            t = self.tf_buffer.lookup_transform(
                'map', f'{self.ns}/base_footprint', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
            qz, qw = t.transform.rotation.z, t.transform.rotation.w
            slam_yaw = 2.0 * math.atan2(qz, qw)
            yaw_err = abs(math.atan2(math.sin(op[2] - slam_yaw),
                                     math.cos(op[2] - slam_yaw)))
            if yaw_err > 0.05 and not self._yaw_warned:
                self.get_logger().warn(
                    f'[GT_MERGE] yaw drift={yaw_err:.3f}rad. '
                    f'Phase 1 SE(2) 보정 미적용 — 정밀 merge 어긋남 가능')
                self._yaw_warned = True
        except Exception:
            pass
        return {
            'height': info.height,
            'width': info.width,
            'resolution': info.resolution,
            'origin_x': info.origin.position.x,
            'origin_y': info.origin.position.y,
        }, True

    # ══════════════════════════════════════════════════════════
    # 통신 범위 모니터링
    # ══════════════════════════════════════════════════════════

    def _monitor_comm(self):
        self._update_my_pose()
        self.in_comm_robots.clear()
        for i in range(self.num_robots):
            if i == self.robot_id:
                continue
            # oracle 우선 — GT pose. 미수신 시 해당 robot 은 통신 범위 판정에서 제외.
            op = self.oracle_poses[i]
            if op is None:
                continue
            ox, oy = op[0], op[1]
            self.other_positions[i] = (ox, oy)
            dist = math.hypot(self.my_x - ox, self.my_y - oy)
            if dist <= COMM_RANGE:
                self.in_comm_robots.add(i)

    def _update_my_pose(self):
        # oracle 우선 — GT pose 가 있으면 TF 무시
        op = self.oracle_poses[self.robot_id]
        if op is not None:
            self.my_x, self.my_y = op[0], op[1]
            return
        # fallback: oracle 첫 수신 전 짧은 윈도우만 TF 사용
        try:
            t = self.tf_buffer.lookup_transform(
                'map', f'{self.ns}/base_footprint',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2))
            self.my_x = t.transform.translation.x
            self.my_y = t.transform.translation.y
        except Exception:
            pass

    # ══════════════════════════════════════════════════════════
    # 맵 broadcast
    # ══════════════════════════════════════════════════════════

    def _publish_shared_map(self):
        # [transitive 공유] 자기 raw local 대신 merged_map(협업 union)을 발행 → 멀티홉 전파.
        # 수신 측은 이를 received_maps 에 담아 다시 merge → 만난 적 없는 robot 정보도 전파됨.
        if self.merged_map is None or self.merged_info is None:
            return
        corrected, ok = self._gt_corrected_info(self.merged_info)
        if not ok:
            return  # oracle 미수신 시 broadcast 보류
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.height = corrected['height']
        msg.info.width = corrected['width']
        msg.info.resolution = corrected['resolution']
        msg.info.origin.position.x = corrected['origin_x']
        msg.info.origin.position.y = corrected['origin_y']
        msg.info.origin.orientation.w = 1.0
        msg.data = self.merged_map.flatten().tolist()
        self.shared_map_pub.publish(msg)

    def _run_kmeans_and_assign(self, participant_ids):
        if self.merged_map is None or self.merged_info is None:
            return
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y

        # 1) oracle 미수신 robot 제외 — 통신 단절 framing 과는 무관(oracle 채널).
        #    participant_ids 순서·길이를 보존하기 위해 사전 필터링.
        valid_pids = [pid for pid in participant_ids
                      if self.oracle_poses[pid] is not None]
        if len(valid_pids) < 2:
            return  # K-means 의미 없음

        # 2) robot_positions — valid_pids 순서 그대로, oracle pose 사용
        robot_positions = [
            (self.oracle_poses[pid][0], self.oracle_poses[pid][1])
            for pid in valid_pids
        ]

        # 3) K-means — valid_pids 길이로 클러스터 수 결정, seed 일관.
        #    [문제 3] 부분 만남이면 불참 robot 구역(최근 center-Voronoi)을 occupied 로 마킹해 제외 후 분할.
        planner = ExplorationPlanner(
            num_robots=len(valid_pids), seed=self.kmeans_seed)
        kmap = self.merged_map
        if len(valid_pids) < self.num_robots:
            missing = [p for p in range(self.num_robots)
                       if p not in valid_pids and p in self.last_centers_by_robot]
            seeds = [(p, self.last_centers_by_robot[p])
                     for p in range(self.num_robots)
                     if p in self.last_centers_by_robot]
            if missing and len(seeds) >= 2:
                rows, cols = np.where(self.merged_map == -1)   # unknown 셀만 대상
                if len(rows) > 0:
                    kmap = self.merged_map.copy()
                    wx = ox + cols * res
                    wy = oy + rows * res
                    cxy = np.array([c for _, c in seeds], dtype=float)
                    spid = np.array([p for p, _ in seeds])
                    d2 = ((wx[:, None] - cxy[:, 0][None, :]) ** 2
                          + (wy[:, None] - cxy[:, 1][None, :]) ** 2)
                    nearest = spid[np.argmin(d2, axis=1)]
                    mask = np.isin(nearest, missing)           # 불참 robot territory
                    kmap[rows[mask], cols[mask]] = 100         # occupied 마킹 → K-means 샘플 제외
                    self.get_logger().info(
                        f"[{self.ns}] [KMEANS_PARTIAL] 불참 {missing} 구역 "
                        f"{int(mask.sum())}셀 제외 후 {len(valid_pids)}-means")
        zones = planner.kmeans_partition(
            kmap, res, ox, oy, robot_positions)

        # 진단 — K-means 결과 cluster_centers 좌표/크기 (분배 sanity 추적)
        centers_log = " ".join(
            [f"({c[0]:.2f},{c[1]:.2f})" for c in planner.cluster_centers])
        sizes_log = " ".join([str(int(len(z))) for z in zones])
        self.get_logger().info(
            f"[{self.ns}] [KMEANS_DEBUG] centers={centers_log} sizes={sizes_log}")

        # 4) 자기 zone 갱신 — valid_pids 안의 자기 인덱스 사용
        if self.robot_id not in valid_pids:
            return  # 자기가 oracle 미수신이면 갱신 불가
        my_idx = valid_pids.index(self.robot_id)
        self.zone_cells = set(zones[my_idx])
        self.planner.cluster_centers[self.robot_id] = planner.cluster_centers[my_idx]

        # 5) payload — participants 는 valid_pids 로 보내야 수신 측에서
        #    `participants.index(self.robot_id)` 가 valid_pids 내 my_idx 와 일치.
        zones_by_robot = {
            str(int(pid)): [[int(c) for c in cell] for cell in zones[idx][:2000]]
            for idx, pid in enumerate(valid_pids)
        }
        centers_native = [[float(v) for v in c] for c in planner.cluster_centers]
        sizes_native = [int(len(z)) for z in zones]

        # 자기 leader 일 때도 랑데뷰용 보관 (수신 측은 _kmeans_assignment_cb 에서 처리)
        self.last_cluster_centers = [tuple(c) for c in centers_native]
        self.last_cluster_sizes = list(sizes_native)
        # [문제 3] robot_id 별 center 보관(부분 만남 제외용). 항목별 — 불참 center 는 유지.
        for idx, pid in enumerate(valid_pids):
            self.last_centers_by_robot[pid] = tuple(centers_native[idx])

        # 6) 전체 만남 cycle (valid_pids == num_robots) 일 때만 next_rv 계산.
        next_rv_field = None
        if len(valid_pids) == self.num_robots:
            rv_pt = self.rv_manager.compute_rendezvous_point(
                [tuple(c) for c in centers_native], sizes_native,
                map_data=self.merged_map, resolution=res, origin_x=ox, origin_y=oy)
            self.next_rv_point = rv_pt
            next_rv_field = [float(rv_pt[0]), float(rv_pt[1])]

        assignment_msg = String()
        payload = {
            'leader': int(self.robot_id),
            'participants': [int(p) for p in valid_pids],
            'centers': centers_native,
            'sizes': sizes_native,
            'zones': zones_by_robot,
        }
        if next_rv_field is not None:
            payload['next_rv'] = next_rv_field
        assignment_msg.data = json.dumps(payload)
        self.kmeans_pub.publish(assignment_msg)
        self.cluster_pub.publish(assignment_msg)
        self.get_logger().info(
            f'[{self.ns}] K-means 실행 + 할당 전파 (참여: {valid_pids}, 내 영역: {len(self.zone_cells)}셀)')

        # task 할당 트리거 — 로봇들이 통신범위에 모여 맵 교환한 "만남" 시점.
        # (baseline 의 전체 랑데부 'all_met' 완료는 잘 안 떠서 여기서 트리거한다.)
        self._rv_event_seq += 1
        rs = String()
        rs.data = json.dumps({'event': 'complete', 'seq': self._rv_event_seq,
                              'leader': int(self.robot_id),
                              'participants': [int(p) for p in valid_pids],
                              'next_rv': next_rv_field,   # 전체 만남이면 [x,y], 부분 만남이면 None
                              'sim_time': self.get_clock().now().nanoseconds / 1e9})
        self.rv_status_pub.publish(rs)
        self.get_logger().info(
            f'[{self.ns}] [RV] task 할당 트리거 발행 (참여 {valid_pids})')

    # ══════════════════════════════════════════════════════════
    # FSM
    # ══════════════════════════════════════════════════════════

    def _tick(self):
        # 현재 FSM 상태를 매 tick 발행 — sim 배터리 모델이 PERFORM_TASK 가속 소모 판정에 사용.
        # (기존엔 RENDEZVOUS/EXPLORE 전이에서만 발행 → EXECUTE/PERFORM/DONE 누락됐음.)
        self.state_pub.publish(String(data=self.state))
        if self._exploration_done or self._battery_dead:   # 종료 신호 또는 배터리 사망 → FSM 중단
            return
        if self._escape_end_time is not None:   # 벽 탈출 중 — FSM/goal 발사 skip (cmd_vel 은 _spin_tick)
            return
        self._publish_rv_marker()   # 랑데부 지점 마커 갱신 (rv_target/next_rv_point 없으면 DELETE)
        if self.state == 'INIT_SCAN':
            elapsed = (self.get_clock().now() - self.init_scan_start).nanoseconds / 1e9
            if elapsed > 8.0:
                # 초기 부트스트랩: 스폰 군집 상태에서 곧장 RENDEZVOUS 진입 →
                # 전체 K-means 1회로 zone + 실제 next_rv_point 확보 후 EXPLORE.
                self.get_logger().info(f'[{self.ns}] INIT_SCAN → RENDEZVOUS (초기 부트스트랩)')
                self._enter_rendezvous(initial=True)
        elif self.state == 'RENDEZVOUS':
            rv_elapsed = (self.get_clock().now() - self.rv_start_time).nanoseconds / 1e9
            self._monitor_comm()  # my_pose + in_comm_robots 최신화

            # ① 이동 윈도우 종료: 현재 통신 범위 내 로봇들과 K-means 후 복귀
            if rv_elapsed >= TRAVEL_WINDOW:
                participants = sorted([self.robot_id] + list(self.in_comm_robots))
                if len(participants) >= 2 and participants[0] == self.robot_id:
                    self._run_kmeans_and_assign(participants)
                if len(participants) >= 2:    # ≥2 만남 → 할당 대기(부분 만남도 VLM 트리거됨)
                    self.get_logger().info(
                        f'[{self.ns}] RENDEZVOUS 윈도우 종료 → WAIT_ALLOC (만남 {len(participants)}대)')
                    self._enter_wait_alloc()
                else:
                    self.get_logger().info(f'[{self.ns}] RENDEZVOUS 윈도우 종료 → EXPLORE (혼자)')
                    self._to_explore()
                return

            # 도착 감지 — rv_arrived 세팅 유일 지점 (분기 ②의 전제이므로 반드시 보존)
            if self.rv_target is not None and not self.rv_arrived:
                dist_to_rv = math.hypot(self.my_x - self.rv_target[0],
                                        self.my_y - self.rv_target[1])
                if dist_to_rv < 1.0:
                    self.rv_arrived = True
                    self.rv_arrived_time = self.get_clock().now()
                    self.get_logger().info(f'[{self.ns}] 랑데뷰 지점 도착 — 통신 대기')

            # 가는 중 Nav2 가 goal abort/reject(navigating=False) + 아직 도착 전 → rv_point 재발사.
            # EXPLORE 는 _plan(3s)이 재발사하지만 RENDEZVOUS 엔 그 주기가 없어 멈춤 → 여기서 대칭 보강.
            # blacklist 무시(공유 약속). 재발사 즉시 navigating=True 라 다음 tick 중복 없음.
            if not self.navigating and not self.rv_arrived and self.rv_target is not None:
                self.get_logger().info(f'[{self.ns}] [RV_RESEND] 랑데부 경로 끊김 → 재발사')
                self._navigate_to(self.rv_target, reason='rendezvous')

            # ② [강화] 전원이 rv점 GATHER_RADIUS 안에 집결 + 맵 수집 완료 → 5초 후 K-means + 복귀.
            #    집결(≤1.5m)이면 서로 ≤3m=COMM_RANGE 라 전 쌍 맵교환이 보장됨(rv 갱신 = 완전 정보공유).
            #    other_positions = GT(oracle) — in_comm 판정과 동일 출처. 미도달 로봇은 ① TRAVEL_WINDOW 가 처리.
            if self.rv_arrived and self.rv_arrived_time is not None and self.rv_target is not None:
                comm_elapsed = (self.get_clock().now() - self.rv_arrived_time).nanoseconds / 1e9
                others = [i for i in range(self.num_robots) if i != self.robot_id]
                all_gathered = all(
                    self.other_positions.get(i) is not None
                    and math.hypot(self.other_positions[i][0] - self.rv_target[0],
                                   self.other_positions[i][1] - self.rv_target[1]) < GATHER_RADIUS
                    for i in others)
                maps_ready = all(i in self.received_maps for i in others)   # 전원 맵 수신(전 쌍 교환)
                if all_gathered and maps_ready and comm_elapsed > 5.0:
                    participants = list(range(self.num_robots))   # 전원
                    if participants[0] == self.robot_id:
                        self._run_kmeans_and_assign(participants)
                    self.get_logger().info(
                        f'[{self.ns}] 전원 rv점 {GATHER_RADIUS:.1f}m 집결 + 맵교환 완료 → WAIT_ALLOC')
                    self._enter_wait_alloc()
                    return

        elif self.state == 'EXPLORE':
            # 자율 랑데뷰 트리거: 탐사 기간 경과 시 스스로 RENDEZVOUS 진입.
            if (self.next_rv_trigger_sec is not None
                    and self.next_rv_point is not None):
                now_sec = self.get_clock().now().nanoseconds / 1e9
                if now_sec >= self.next_rv_trigger_sec:
                    self._enter_rendezvous()

        elif self.state == 'EXECUTE_TASK':
            # 할당받은 task 위치로 이동 (Nav2 reason='task'). 도착하면 PERFORM.
            self._update_my_pose()
            if self.task_position is None:
                self.my_task_id = None
                self.state = 'EXPLORE'
                return
            if self._abandon_if_expired():       # 가는 중 마감 초과(빨강) → 포기 EXPLORE
                return
            dist = math.hypot(self.my_x - self.task_position[0],
                              self.my_y - self.task_position[1])
            if dist < TASK_ARRIVE_DIST:
                self._cancel_goal()
                self.state = 'PERFORM_TASK'
                self._task_work = self._task_progress0   # 진행분 이어받기 (없으면 0; budget-abandon 보존)
                self._perform_last_t = self.get_clock().now()
                self.get_logger().info(
                    f'[{self.ns}] [TASK_ARRIVE] task {self.my_task_id} 도착 → PERFORM 시작 '
                    f'(work={self.task_duration:.0f}, peers={self.coalition_peers})')
                return
            # 총 예산 초과 → task 포기, 탐사 복귀 (데드락 방지)
            if self.task_exec_start is not None:
                budget_el = (self.get_clock().now() - self.task_exec_start).nanoseconds / 1e9
                if budget_el > TASK_EXEC_BUDGET:
                    self.get_logger().warn(
                        f'[{self.ns}] [TASK_GIVEUP] task {self.my_task_id} 예산 초과 → EXPLORE')
                    rs = String()
                    rs.data = json.dumps({'task_id': self.my_task_id,
                                          'robot_id': int(self.robot_id),
                                          'status': 'released',
                                          'sim_time': self.get_clock().now().nanoseconds / 1e9})
                    self.task_status_pub.publish(rs)
                    self._cancel_goal()
                    self.my_task_id = None
                    self.task_position = None
                    self.state = 'EXPLORE'
                    return
            # goal 끝났는데 미도착 → 재발사 / nav timeout 이면 cancel(다음 tick 재발사)
            if not self.navigating:
                self._navigate_to(self.task_position, reason='task')
            elif self.nav_start_time is not None:
                nav_el = (self.get_clock().now() - self.nav_start_time).nanoseconds / 1e9
                if nav_el > TASK_NAV_TIMEOUT:
                    self._cancel_goal()

        elif self.state == 'PERFORM_TASK':
            # 작업량 모델: present(task 반경 내 로봇 수)만큼 작업 누적. work>=base 면 완료.
            # 먼저 도착 로봇은 즉시 누적(혼자 1배속), peer 합류 시점부터 가속(present↑).
            self._update_my_pose()
            if self._abandon_if_expired():       # 수행 중 마감 초과(빨강) → 포기 EXPLORE
                return
            now = self.get_clock().now()
            present = 1 + sum(1 for p in self.coalition_peers
                              if self._peer_near(p, self.task_position))
            if self._perform_last_t is not None:
                dt = (now - self._perform_last_t).nanoseconds / 1e9
                # 선형 coalition 완료모델(논문 식12 Ln/k 정합) — allocator effective_duration(base/n) 과 동형:
                # present=N → N배속 → 완료시간 base/N. (지수 r^(n-1) 에서 전환 — '몰빵' degeneracy 제거)
                rate = float(present)
                # floor: 완료시간 ≥ coalition_min (작업률 상한). base≫min 이라 보통 비활성.
                if self.coalition_min > 0 and self.task_duration > 0:
                    rate = min(rate, self.task_duration / self.coalition_min)
                self._task_work += dt * rate
            self._perform_last_t = now
            # Plan B: 진행분 주기 발행(증원 판단용 remaining; present 무관 항상). task_manager 가 수신.
            now_s = now.nanoseconds / 1e9
            if self._progress_pub_t is None or now_s - self._progress_pub_t >= 5.0:
                self._progress_pub_t = now_s
                ps = String()
                ps.data = json.dumps({'task_id': self.my_task_id, 'robot_id': int(self.robot_id),
                                      'status': 'progress', 'work': round(self._task_work, 1),
                                      'base': self.task_duration, 'sim_time': now_s})
                self.task_status_pub.publish(ps)
            if present > 1:   # coalition 가시화: 혼자면 base, N대면 N배속(선형 단축)
                now_s = now.nanoseconds / 1e9
                if self._coal_log_t is None or now_s - self._coal_log_t >= 10.0:
                    self._coal_log_t = now_s
                    self.get_logger().info(
                        f'[{self.ns}] [COALITION] task {self.my_task_id} present={present} '
                        f'rate={present}x '
                        f'work={self._task_work:.0f}/{self.task_duration:.0f}')
            if self._task_work >= self.task_duration:
                rs = String()
                rs.data = json.dumps({
                    'task_id': self.my_task_id, 'robot_id': int(self.robot_id),
                    'status': 'done',
                    'sim_time': now.nanoseconds / 1e9})
                self.task_status_pub.publish(rs)
                self.get_logger().info(
                    f'[{self.ns}] [TASK_DONE] task {self.my_task_id} 완료 (작업량 소진) → EXPLORE')
                self.my_task_id = None
                self.task_position = None
                self.state = 'EXPLORE'

        elif self.state == 'WAIT_ALLOC':
            # 랑데부 후 /task_allocation 대기(정지). 도착하면 _task_allocation_cb 가 전이.
            waited = (self.get_clock().now() - self._wait_alloc_start).nanoseconds / 1e9
            if waited > ALLOC_WAIT:
                self.get_logger().warn(f'[{self.ns}] 할당 대기 {ALLOC_WAIT:.0f}s 초과 → EXPLORE')
                self._to_explore()

        # 이동량 기반 stuck 복구 — EXPLORE·RENDEZVOUS 공통. navigate 중인데 STUCK_DIST 미만
        # 이동이 STUCK_TIME 지속되면 stuck 으로 보고 개입(Nav2 의 무한 wait/recovery 대비).
        # spin/INIT_SCAN/랑데뷰 대기 중엔 navigating=False 라 자연히 안 걸림(오발동 없음).
        if (self.navigating and self.current_goal is not None
                and self._progress_pos is not None):
            self._update_my_pose()
            moved = math.hypot(self.my_x - self._progress_pos[0],
                               self.my_y - self._progress_pos[1])
            if moved >= STUCK_DIST:
                self._progress_pos = (self.my_x, self.my_y)
                self._progress_time = self.get_clock().now()
            elif (self.get_clock().now() - self._progress_time).nanoseconds / 1e9 > STUCK_TIME:
                self._handle_stuck()

    # ══════════════════════════════════════════════════════════
    # Frontier 계획 (local_map 기반)
    # ══════════════════════════════════════════════════════════

    def _refresh_frontiers(self):
        """merged_map 기준 frontier 검출 → zone/margin/blacklist 필터 → 마커 발행 + current_frontiers 갱신.
        navigating 중에도 호출돼 peer 병합으로 무효화된 frontier 를 즉시 제거(stale 방지). 반환=world_f_filtered."""
        if self.merged_map is None or self.merged_info is None:
            return []
        h, w = self.merged_map.shape
        grid_frontiers_all = self.frontier_detector.detect(self.merged_map)
        # zone(K-means 자기영역) 쪽으로 확장 가능한 frontier 우선 — merged_map 기준 unknown 이웃 + zone 멤버.
        if self.zone_cells:
            grid_frontiers = []
            for (r, c) in grid_frontiers_all:
                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr, nc = r + dr, c + dc
                    if (0 <= nr < h and 0 <= nc < w and self.merged_map[nr, nc] == -1
                            and (nr, nc) in self.zone_cells):
                        grid_frontiers.append((r, c))
                        break
            if not grid_frontiers:
                grid_frontiers = grid_frontiers_all   # zone 안 없으면 전체 fallback
        else:
            grid_frontiers = grid_frontiers_all
        if not grid_frontiers:
            self.current_frontiers = []
            self._publish_frontier_markers([])        # stale 마커 제거(DELETEALL)
            return []
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y
        world_f = self.frontier_detector.to_world(grid_frontiers, res, ox, oy)
        margin = 1   # 큰 환경의 초기 narrow map 폭에서도 frontier 후보 살리기
        world_f = [(wx, wy) for (wx, wy) in world_f
                   if margin <= int((wy - oy) / res) < h - margin
                   and margin <= int((wx - ox) / res) < w - margin]
        if not world_f:
            self.current_frontiers = []
            self._publish_frontier_markers([])
            return []
        world_f_filtered = [(wx, wy) for (wx, wy) in world_f if not self._is_blacklisted(wx, wy)]
        if not world_f_filtered:
            self.failed_goals.clear()
            world_f_filtered = world_f
        self._publish_frontier_markers(world_f_filtered)
        self.current_frontiers = world_f_filtered
        return world_f_filtered

    def _plan(self):
        if self.state != 'EXPLORE':
            return
        # spin/escape 중에는 새 goal 발사 X (cmd_vel 충돌 방지).
        if (self._spin_end_time is not None
                and self.get_clock().now() < self._spin_end_time):
            return
        if self._escape_end_time is not None:
            return
        if self.merged_map is None or self.merged_info is None:
            return
        if self.navigating:
            if self.current_goal is not None:
                self._check_goal_validity()
            # 이동 중에도 frontier 마커를 throttle 로 갱신(peer 병합 즉시 반영 → stale frontier 제거).
            # goal 은 바꾸지 않음(시각화·frontier_count 신선도만).
            if (self._fmarker_t is None or
                    (self.get_clock().now() - self._fmarker_t).nanoseconds / 1e9 >= FMARKER_REFRESH):
                self._fmarker_t = self.get_clock().now()
                self._refresh_frontiers()
            return

        # frontier 검출·zone/margin/blacklist 필터·마커발행을 _refresh_frontiers 로 일원화
        # (이동 중 갱신과 동일 경로 — stale 방지). goal 선택은 아래서만.
        world_f_filtered = self._refresh_frontiers()
        if not world_f_filtered:
            self.get_logger().info(f'[{self.ns}] Frontier 없음')
            return
        h, w = self.merged_map.shape
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y
        active_bl = self._get_active_blacklist()

        robot_dict = {
            'id': self.robot_id, 'x': self.my_x, 'y': self.my_y,
            'navigating': False, 'visited': self.visited,
            'zone_cells': self.zone_cells, 'failed_goals': active_bl,
        }
        if self.merged_info is not None:
            map_info_dict = {
                'resolution': self.merged_info.resolution,
                'origin_x': self.merged_info.origin.position.x,
                'origin_y': self.merged_info.origin.position.y,
            }
        else:
            map_info_dict = {'resolution': res, 'origin_x': ox, 'origin_y': oy}

        assignments = self.planner.assign_targets(world_f_filtered, [robot_dict], map_info_dict)

        # 새 정책: (1) zone 안 frontier 우선 → (2) cluster_center 직접 → (3) fallback.
        # 우측 cluster 받은 robot 이 우측으로 가도록 보장: assign_targets 결과가
        # zone 밖이면 일단 cluster_center 로 이동해 거기서 새 frontier 검출.
        target = None
        target_reason = 'frontier'  # 기본값. cluster 분기에서만 'cluster' 로 갱신.

        # (1) zone 안 frontier 우선 — assign_targets 결과 frontier 의 4-이웃 unknown
        #     이 자기 zone_cells 에 있으면 그 frontier 사용 (4g 검사 재사용).
        if self.zone_cells and self.robot_id in assignments:
            f = assignments[self.robot_id]
            res2 = self.merged_info.resolution if self.merged_info else res
            ox2 = self.merged_info.origin.position.x if self.merged_info else ox
            oy2 = self.merged_info.origin.position.y if self.merged_info else oy
            fr = int((f[1] - oy2) / res2)
            fc = int((f[0] - ox2) / res2)
            h2, w2 = (self.merged_map.shape
                      if self.merged_map is not None else (None, None))
            in_zone = False
            if h2:
                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr, nc = fr + dr, fc + dc
                    if 0 <= nr < h2 and 0 <= nc < w2:
                        if (self.merged_map[nr, nc] == -1
                                and (nr, nc) in self.zone_cells):
                            in_zone = True
                            break
            if in_zone:
                target = f

        # (2) zone 안 frontier 없음 → cluster_center 직접. 자기 위치와 너무 가까우면
        #     이미 zone 도착 — skip 하고 fallback frontier 로. blacklist 된
        #     cluster center 는 unreachable 로 간주, fallback 으로 넘김.
        if target is None:
            c_k = self.planner.cluster_centers[self.robot_id]
            if c_k != (0.0, 0.0):
                if (not self._is_blacklisted(c_k[0], c_k[1])
                        and math.hypot(self.my_x - c_k[0],
                                       self.my_y - c_k[1]) > 1.5
                        and self._has_unknown_near(c_k[0], c_k[1])):
                    # cluster_center 가 이미 탐사됨(주변 known)이면 skip → (3) 전체 frontier
                    # = 다른 구역의 미탐사 frontier 로 이동(zone 다 본 로봇이 놀지 않게).
                    target = c_k
                    target_reason = 'cluster'
                    self.get_logger().info(
                        f"[{self.ns}] [GOAL_TO_CLUSTER] "
                        f"center=({c_k[0]:.2f},{c_k[1]:.2f})")

        # (3) fallback — 기존 assign_targets 결과 그대로
        if target is None and self.robot_id in assignments:
            target = assignments[self.robot_id]

        if target is None:
            return

        # A* 도달 가능성 확인 + 시각화 path publish. 장애물을 로봇 반경만큼 팽창(C-space)해
        # "로봇 폭으로 통과 가능한" 경로만 인정 → Nav2 가 못 가는 좁은 틈을 목표로 안 보냄.
        # start/goal 은 팽창맵 free 셀로 snap(벽 근접 보정). 실패 시 target 일시 blacklist.
        grid = self._inflated_obstacle_grid()
        start = (int((self.my_y - oy) / res), int((self.my_x - ox) / res))
        goal = (int((target[1] - oy) / res), int((target[0] - ox) / res))
        if not (0 <= start[0] < h and 0 <= start[1] < w
                and 0 <= goal[0] < h and 0 <= goal[1] < w):
            return
        start = self._snap_to_free_cell(grid, start)
        goal = self._snap_to_free_cell(grid, goal)
        if start is None or goal is None:
            self.failed_goals[(round(target[0], 1), round(target[1], 1))] = _time.time() + BLACKLIST_TTL
            return
        path = astar(grid, start, goal)
        if not path:
            self.failed_goals[(round(target[0], 1), round(target[1], 1))] = _time.time() + BLACKLIST_TTL
            return
        astar_world = grid_path_to_world(path, res, ox, oy)
        self.astar_path = astar_world
        self._publish_astar_path(astar_world)

        # 팽창맵에서 free 로 snap 된 목표(world)로 이동 — Nav2 가 안전하게 도달 가능한 셀.
        goal_world = (ox + goal[1] * res, oy + goal[0] * res)
        self._navigate_to(goal_world, reason=target_reason)

    def _has_unknown_near(self, wx, wy, radius_cells=5):
        """world (wx,wy) 의 merged_map 격자 주변 ±radius_cells 에 unknown(-1) 이 있는지.
        cluster_center·goal 이 '아직 탐사할 게 남은 곳'인지 판정 — 두 호출부 동일 기준."""
        if self.merged_map is None or self.merged_info is None:
            return False
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y
        h, w = self.merged_map.shape
        gc = int((wx - ox) / res)
        gr = int((wy - oy) / res)
        if not (0 <= gr < h and 0 <= gc < w):
            return False
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                nr, nc = gr + dr, gc + dc
                if 0 <= nr < h and 0 <= nc < w and self.merged_map[nr, nc] == -1:
                    return True
        return False

    def _check_goal_validity(self):
        if self.merged_map is None or self.current_goal is None:
            return
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y
        h, w = self.merged_map.shape
        gx, gy = self.current_goal
        gc = int((gx - ox) / res)
        gr = int((gy - oy) / res)
        if not (0 <= gr < h and 0 <= gc < w):
            return                              # bounds 밖 — 판정 보류(기존 거동)
        if not self._has_unknown_near(gx, gy):
            self._cancel_goal()
            self.get_logger().info(f'[{self.ns}] 목표 이미 탐사됨 → 재계획')

    def _handle_stuck(self):
        """이동량 기반 stuck 복구. 벽 탈출(후진+회전, _spin_tick) 후 _after_escape 가
        EXPLORE 는 막힌 목표 blacklist→재계획, RENDEZVOUS 는 rv_point 재발사."""
        goal = self.current_goal
        self.get_logger().warn(
            f'[{self.ns}] STUCK {STUCK_TIME:.0f}s 무이동 → 복구 (state={self.state}, goal={goal})')
        self._cancel_goal()   # navigating=False, current_goal=None
        if self.state == 'RENDEZVOUS':
            self._rv_stuck_count += 1
            if self._rv_stuck_count >= 3:
                # 도달불가 rv점에 3회 연속 막힘 → 랑데부 포기, 탐사 복귀(TRAVEL_WINDOW 낭비 방지)
                self.get_logger().warn(
                    f'[{self.ns}] RENDEZVOUS STUCK {self._rv_stuck_count}회 → 랑데부 포기, EXPLORE 복귀')
                self._escape_then = 'explore_after_rv'
            else:
                self._escape_then = 'rendezvous'
        elif goal is not None:
            # 막힌 목표 점을 일시 blacklist (_is_blacklisted 가 반경으로 확장 적용). 다음 _plan 이 다른 곳 선택.
            self.failed_goals[(round(goal[0], 1), round(goal[1], 1))] = _time.time() + BLACKLIST_TTL
            self._escape_then = 'explore'
        else:
            self._escape_then = None
        # 벽에서 후진+회전으로 떼어낸 뒤(_spin_tick) _after_escape 가 재발사/재계획.
        self._escape_end_time = self.get_clock().now() + rclpy.duration.Duration(seconds=ESCAPE_DURATION)
        self.get_logger().info(
            f'[{self.ns}] [ESCAPE] 후진+회전 {ESCAPE_DURATION:.1f}s 시작 → {self._escape_then}')

    # ══════════════════════════════════════════════════════════
    # Nav2 이동
    # ══════════════════════════════════════════════════════════

    # ── 식(9) 랑데부 위험 경로 정책 (p_m 미지통과 vs p_k 안전) ──
    def _navigate_rendezvous_with_policy(self, target):
        """랑데부 이동에 식(9) 적용: merged_map 으로 미지통과 최단(p_m)·안전(p_k) 두 경로를
        A* 로 구해 select_route_policy 로 선택, 선택 경로를 NavigateThroughPoses 로 추종.
        맵/경로가 없으면 기존 단일-goal NavigateToPose 로 폴백."""
        route = self._plan_rendezvous_route(target)
        if route is None:
            self._navigate_to(target, reason='rendezvous')
            return
        path_world, use_shortest, n_unk, pm_len, pk_len = route
        self.get_logger().info(
            f'[{self.ns}] [RV_ROUTE] {"p_m(미지통과)" if use_shortest else "p_k(안전)"} '
            f'γ={self._rv_gamma} p_m={pm_len:.1f} n_unk={n_unk} p_k={pk_len:.1f}')
        if not self._navigate_through(path_world, reason='rendezvous'):
            self._navigate_to(target, reason='rendezvous')

    def _plan_rendezvous_route(self, target):
        """식(9) 경로 산출. (path_world, use_shortest, n_unk, p_m_len, p_k_len) 또는 None."""
        if self.merged_map is None or self.merged_info is None:
            return None
        m = self.merged_map
        h, w = m.shape
        if h * w > 1_000_000:          # 과대 맵 — A* 2회 비용 회피, 단일-goal 폴백
            return None
        self._update_my_pose()
        res = self.merged_info.resolution
        ox = self.merged_info.origin.position.x
        oy = self.merged_info.origin.position.y

        def to_grid(wx, wy):
            c = max(0, min(w - 1, int((wx - ox) / res)))
            r = max(0, min(h - 1, int((wy - oy) / res)))
            return (r, c)

        start = to_grid(self.my_x, self.my_y)
        goal = to_grid(target[0], target[1])
        if start == goal:
            return None
        grid_pm = (m > 50).astype(np.uint8)               # occupied 만 차단 (unknown·free 통행)
        grid_pk = ((m > 50) | (m < 0)).astype(np.uint8)   # known free 만 통행 (unknown 도 차단)
        for g in (grid_pm, grid_pk):                       # 시작/목표 셀은 통행 가능 보장
            g[start] = 0
            g[goal] = 0
        path_m = astar(grid_pm, start, goal)
        path_k = astar(grid_pk, start, goal)
        if path_m is None and path_k is None:
            return None
        pm_world = grid_path_to_world(path_m, res, ox, oy) if path_m else None
        pk_world = grid_path_to_world(path_k, res, ox, oy) if path_k else None
        pm_len = path_length(pm_world) if pm_world else float('inf')
        pk_len = path_length(pk_world) if pk_world else float('inf')
        n_unk = sum(1 for (r, c) in path_m if m[r, c] == -1) if path_m else 0
        if path_k is None:                                 # 안전 경로 없음 → 미지통과 강제
            use_shortest = True
        elif path_m is None:                               # 단축 경로 없음 → 안전 강제
            use_shortest = False
        else:
            use_shortest = self.rv_manager.select_route_policy(
                pm_len, float(n_unk), pk_len)['use_shortest']
        chosen = pm_world if use_shortest else pk_world
        stride = max(1, int(round(0.4 / res)))             # ~0.4m 간격 웨이포인트로 다운샘플
        sparse = chosen[::stride]
        if sparse[-1] != chosen[-1]:
            sparse.append(chosen[-1])
        return (sparse, use_shortest, n_unk, pm_len, pk_len)

    def _navigate_through(self, path_world, reason='rendezvous'):
        """선택 경로(world 좌표)를 NavigateThroughPoses 로 추종. 발사 성공 시 True.
        nav 상태(navigating·current_goal·_goal_handle·_nav_seq)는 _navigate_to 와 동일
        규약을 따라 기존 도착/stuck/cancel 콜백과 호환."""
        if not path_world or len(path_world) < 2:
            return False
        if not self.nav_poses_client.wait_for_server(timeout_sec=0.5):
            return False
        self._nav_seq += 1
        seq = self._nav_seq
        stamp = self.get_clock().now().to_msg()
        goal = NavigateThroughPoses.Goal()
        poses = []
        for (wx, wy) in path_world:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = stamp
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            poses.append(ps)
        goal.poses = poses
        future = self.nav_poses_client.send_goal_async(goal)
        future.add_done_callback(lambda f, s=seq: self._goal_response_cb(f, s))
        self.current_goal = path_world[-1]
        self.navigating = True
        self.nav_start_time = self.get_clock().now()
        self._current_nav_reason = reason
        self._update_my_pose()
        self._progress_pos = (self.my_x, self.my_y)
        self._progress_time = self.get_clock().now()
        return True

    def _navigate_to(self, target, reason='frontier'):
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            return
        self._nav_seq += 1
        seq = self._nav_seq
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(target[0])
        goal.pose.pose.position.y = float(target[1])
        goal.pose.pose.orientation.w = 1.0
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(lambda f, s=seq: self._goal_response_cb(f, s))
        self.current_goal = target
        self.navigating = True
        self.nav_start_time = self.get_clock().now()
        self._current_nav_reason = reason  # 도착 분기에서 cluster spin 트리거 식별용
        # 동시 할당 검출용 — reason 으로 frontier/rendezvous 분리 (rendezvous 는
        # 의도된 동일 목표 수렴이라 동시 할당 검출에서 제외돼야 한다).
        self.get_logger().info(
            f'[GOAL_ASSIGN] robot={self.ns} reason={reason} '
            f'target=({target[0]:.2f},{target[1]:.2f}) '
            f't={self.get_clock().now().nanoseconds * 1e-9:.2f}')
        # 이동량 기반 stuck 감지용 진척 체크포인트 리셋 (새 goal 발사 시점).
        self._update_my_pose()
        self._progress_pos = (self.my_x, self.my_y)
        self._progress_time = self.get_clock().now()

    def _goal_response_cb(self, future, seq):
        if seq != self._nav_seq:
            try:
                goal_handle = future.result()
                if goal_handle.accepted:
                    goal_handle.cancel_goal_async()
            except Exception:
                pass
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.navigating = False
            self.current_goal = None
            self.nav_start_time = None
            self._current_nav_reason = None
            return
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f, s=seq: self._goal_result_cb(f, s))

    def _goal_result_cb(self, future, seq):
        if seq != self._nav_seq:
            return
        self._goal_handle = None
        self._update_my_pose()
        if self.current_goal:
            dist = math.hypot(self.my_x - self.current_goal[0], self.my_y - self.current_goal[1])
            if dist < 1.0:
                self.visited.append(self.current_goal)
                # cluster_center 도착 → 360° spin 트리거 (doorway 너머 frontier 검출).
                # Nav2 goal 종료 직후라 Nav2 의 cmd_vel publish 와 충돌 없음.
                if self._current_nav_reason == 'cluster':
                    duration = rclpy.duration.Duration(seconds=SPIN_DURATION)
                    self._spin_end_time = self.get_clock().now() + duration
                    self.get_logger().info(
                        f'[{self.ns}] [CLUSTER_SPIN] 시작 ({SPIN_DURATION:.1f}s, '
                        f'angular.z={SPIN_ANGULAR_Z})')
            else:
                key = (round(self.current_goal[0], 1), round(self.current_goal[1], 1))
                self.failed_goals[key] = _time.time() + BLACKLIST_TTL
            self.current_goal = None
        self.navigating = False
        self.nav_start_time = None
        self._current_nav_reason = None

    def _cancel_goal(self):
        self._nav_seq += 1
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._goal_handle = None
        self.navigating = False
        self.current_goal = None
        self.nav_start_time = None
        self._current_nav_reason = None

    def _exploration_done_cb(self, msg):
        """탐사 종료 신호 → goal 취소 + 즉시 정지 + FSM 중단 (1회만)."""
        if not msg.data or self._exploration_done:
            return
        self._exploration_done = True
        self._cancel_goal()
        self._spin_end_time = None
        self.cmd_vel_pub.publish(Twist())   # 0 속도 — 즉시 정지
        self.get_logger().info(
            f'[{self.ns}] 탐사 종료 신호 수신 → 정지 (직전 state={self.state})')
        self.state = 'DONE'

    def _battery_cb(self, msg):
        """배터리 0% → goal 취소 + 즉시 정지 + FSM 중단 (1회, 영구). _exploration_done_cb 미러."""
        if msg.data > 0.0 or self._battery_dead:
            return
        self._battery_dead = True
        self._cancel_goal()
        self._spin_end_time = None
        self.cmd_vel_pub.publish(Twist())   # 0 속도 — 즉시 정지
        self.get_logger().info(
            f'[{self.ns}] 배터리 0% → 정지 (직전 state={self.state})')
        self.state = 'DEAD'

    def _spin_tick(self):
        """cmd_vel 시한부 발행 타이머 (0.1s). 우선순위: 벽 탈출(escape) > cluster spin.
        escape = STUCK 후 후진+회전(Nav2 recovery 대체), spin = cluster 도착 후 360° 회전.
        """
        if self._exploration_done or self._battery_dead:
            return
        now = self.get_clock().now()
        # escape: 벽 탈출 후진+회전 (spin 보다 우선)
        if self._escape_end_time is not None:
            if now < self._escape_end_time:
                msg = Twist()
                msg.linear.x = ESCAPE_VX
                msg.angular.z = ESCAPE_WZ
                self.cmd_vel_pub.publish(msg)
            else:
                self.cmd_vel_pub.publish(Twist())   # 정지
                self._escape_end_time = None
                self._after_escape()
            return
        # spin: cluster_center 도착 후 360°
        if self._spin_end_time is None:
            return
        if now < self._spin_end_time:
            msg = Twist()
            msg.angular.z = SPIN_ANGULAR_Z
            self.cmd_vel_pub.publish(msg)
        else:
            stop = Twist()  # 모든 필드 0 — 정지
            self.cmd_vel_pub.publish(stop)
            self._spin_end_time = None
            self.get_logger().info(f'[{self.ns}] [CLUSTER_SPIN] 완료')

    def _after_escape(self):
        """벽 탈출 완료 → 기록된 행동. RENDEZVOUS 면 rv_point 재발사, EXPLORE 는 _plan 이 재계획."""
        self.get_logger().info(f'[{self.ns}] [ESCAPE] 완료 → {self._escape_then}')
        if (self._escape_then == 'rendezvous' and self.state == 'RENDEZVOUS'
                and self.next_rv_point is not None):
            self.rv_target = self.next_rv_point
            self._navigate_to(self.next_rv_point, reason='rendezvous')
        elif self._escape_then == 'explore_after_rv':
            self._to_explore()   # 랑데부 반복 STUCK → 탐사 복귀
        self._escape_then = None

    # ══════════════════════════════════════════════════════════
    # 유틸리티
    # ══════════════════════════════════════════════════════════

    def _get_active_blacklist(self) -> set:
        now = _time.time()
        expired = [k for k, t in self.failed_goals.items() if now >= t]
        for k in expired:
            del self.failed_goals[k]
        return set(self.failed_goals.keys())

    def _is_blacklisted(self, wx, wy) -> bool:
        """활성 blacklist 점 중 하나라도 BLACKLIST_RADIUS(m) 안이면 True (만료분 제거)."""
        now = _time.time()
        hit = False
        for k in list(self.failed_goals.keys()):
            if now >= self.failed_goals[k]:
                del self.failed_goals[k]
                continue
            if math.hypot(wx - k[0], wy - k[1]) < BLACKLIST_RADIUS:
                hit = True
        return hit

    def _inflated_obstacle_grid(self) -> np.ndarray:
        """merged_map 의 occupied(>50)를 로봇 반경(ROBOT_INFLATE_CELLS)만큼 팽창한 장애물 grid(1=막힘).
        A* 가 로봇 폭으로 실제 통과 가능한 경로만 찾도록 함 (scipy 없이 numpy 4-이웃 dilation)."""
        infl = (self.merged_map > 50)
        for _ in range(ROBOT_INFLATE_CELLS):
            g = infl.copy()
            g[1:, :] |= infl[:-1, :]
            g[:-1, :] |= infl[1:, :]
            g[:, 1:] |= infl[:, :-1]
            g[:, :-1] |= infl[:, 1:]
            infl = g
        return infl.astype(np.uint8)

    def _snap_to_free_cell(self, grid: np.ndarray, cell: tuple, max_r: int = 12):
        """grid(1=장애물)에서 cell 이 막혀 있으면 가장 가까운 free 셀로 나선 탐색 snap.
        반경 max_r 안에 free 없으면 None. (벽/문틀에 박힌 start/goal 보정)"""
        h, w = grid.shape
        r0, c0 = cell
        if 0 <= r0 < h and 0 <= c0 < w and grid[r0, c0] == 0:
            return cell
        for rad in range(1, max_r + 1):
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    if abs(dr) != rad and abs(dc) != rad:
                        continue
                    nr, nc = r0 + dr, c0 + dc
                    if 0 <= nr < h and 0 <= nc < w and grid[nr, nc] == 0:
                        return (nr, nc)
        return None

    def _sample_trajectory(self):
        self._update_my_pose()
        if (not self.trajectory or
                math.hypot(self.my_x - self.trajectory[-1][0],
                           self.my_y - self.trajectory[-1][1]) > 0.05):
            self.trajectory.append((self.my_x, self.my_y))
        self._publish_path()

    def _publish_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for (px, py) in self.trajectory:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def _publish_frontier_markers(self, frontiers):
        arr = MarkerArray()
        delete = Marker()
        delete.action = 3
        delete.header.frame_id = 'map'
        delete.ns = 'frontiers'
        arr.markers.append(delete)
        for idx, (fx, fy) in enumerate(frontiers):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'frontiers'
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = fx
            m.pose.position.y = fy
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.color.r, m.color.g, m.color.b = ROBOT_COLORS[self.robot_id % len(ROBOT_COLORS)]
            m.color.a = 1.0
            arr.markers.append(m)
        self.frontier_pub.publish(arr)

    def _publish_rv_marker(self):
        # 랑데부 지점 시각화: 진행 중 rv_target 우선, 없으면 합의된 next_rv_point.
        # 둘 다 없으면 DELETE 로 이전 마커 제거. 색은 로봇별(ROBOT_COLORS), 모양은 큰 실린더.
        pt = self.rv_target if self.rv_target is not None else self.next_rv_point
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'rendezvous'
        m.id = 0
        if pt is None:
            m.action = Marker.DELETE
        else:
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(pt[0])
            m.pose.position.y = float(pt[1])
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2.0   # 지름 2.0m = 반지름 1.0m (도착 판정 dist_to_rv < 1.0 과 일치)
            m.scale.z = 0.4
            cr, cg, cb = ROBOT_COLORS[self.robot_id % len(ROBOT_COLORS)]
            m.color.r, m.color.g, m.color.b, m.color.a = cr, cg, cb, 0.5
        self.rv_marker_pub.publish(m)

    def _publish_astar_path(self, astar_world):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for (px, py) in astar_world:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(px)
            ps.pose.position.y = float(py)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.astar_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotAgentNode()
    rclpy.spin(node)
    rclpy.shutdown()
