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
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Bool
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from tf2_ros import Buffer, TransformListener
from action_msgs.msg import GoalStatus

from multi_explorer.core.exploration_planner import ExplorationPlanner
from multi_explorer.core.rendezvous_manager import RendezvousManager
from multi_explorer.perception.frontier_detector import FrontierDetector
from multi_explorer.perception.map_merger import MapMerger
from multi_explorer.planning.astar_planner import astar
from multi_explorer.planning.path_utils import grid_path_to_world

COMM_RANGE = 3.0
MERGE_COOLDOWN = 15.0
PLAN_PERIOD = 3.0
BLACKLIST_TTL = 30.0
RENDEZVOUS_TIMEOUT = 30.0
RV_MAX_RETRY = 3     # RENDEZVOUS 타임아웃 시 새 rv point 로 재시도 최대 횟수.
                     # 초과 시 EXPLORE 복귀 — 무한 재시도 방지.
MERGE_PERIOD = 2.0
NAV_TIMEOUT = 15.0   # EXPLORE 의 navigate 가 이 시간(sim sec) 안에 끝나지 않으면
                     # cancel + blacklist. Nav2 BT 의 wait 무한 fallback 방지.
SPIN_DURATION = 8.0  # cluster_center 도착 후 360° spin 지속 시간 (sec).
                     # angular.z=1.0 rad/s 면 8s ≈ 458° (한 바퀴 + 여유).
SPIN_ANGULAR_Z = 1.0 # cluster_center 도착 후 spin 각속도 (rad/s).

# RViz 시각화 — 로봇별 구분 색 (frontier·rendezvous 마커 공용). robot_id 로 인덱싱.
ROBOT_COLORS = [(0.9, 0.1, 0.1), (0.1, 0.8, 0.2), (0.2, 0.4, 1.0)]  # tb3_0 빨강 / tb3_1 초록 / tb3_2 파랑

# Spawn pose offset 은 sim/Gazebo 둘 다 single `map` world frame 을 쓰므로 불필요.
# slam_toolbox 가 publish 하는 `/{ns}/map` 의 origin 은 이미 world 좌표.
# 진단 결과: `tf2_echo map tb3_*/base_footprint` 가 sim 의 ROBOT_STARTS 와 일치.


class RobotAgentNode(Node):
    def __init__(self):
        super().__init__('robot_agent_node')

        self.declare_parameter('robot_id', 0)
        self.declare_parameter('robot_ns', 'tb3_0')
        self.declare_parameter('num_robots', 3)
        # string 으로 선언 — LaunchConfiguration 이 항상 string substitution 이므로
        # int default 로 선언하면 런타임에 타입 충돌 발생
        self.declare_parameter('kmeans_seed', '42')

        self.robot_id = self.get_parameter('robot_id').value
        self.ns = self.get_parameter('robot_ns').value
        self.num_robots = self.get_parameter('num_robots').value
        self.kmeans_seed = int(self.get_parameter('kmeans_seed').value)
        self.all_ns = [f'tb3_{i}' for i in range(self.num_robots)]

        # ── 상태 ──
        self.state = 'INIT_SCAN'
        self.init_scan_start = self.get_clock().now()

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
        self.rv_manager = RendezvousManager()
        self.zone_cells = set()
        self.navigating = False
        self.nav_start_time = None   # NAV_TIMEOUT 측정용
        self.current_goal = None
        self._goal_handle = None
        self._nav_seq = 0
        self.failed_goals = {}
        self.visited = []
        self.trajectory = []
        self.astar_path = []
        self.current_frontiers = []

        # 랑데뷰
        self.rv_start_time = self.get_clock().now()
        self.rv_target = None
        self.rv_arrived = False     # 랑데뷰 지점 도착 여부 (도착 후 통신 시간 대기용)
        self.rv_arrived_time = None # 도착 시각 (통신 시간 만료 판단용)
        self._rv_retry_count = 0    # 현재 RENDEZVOUS 사이클에서 재시도한 횟수
        self.last_cluster_centers = []  # 최근 cluster_info 의 centers (fallback 용)
        self.last_cluster_sizes = []
        # 다음 랑데부 위치 — 전체 만남 (participants == num_robots) 시점에 leader 가
        # 계산해 cluster_info JSON 의 `next_rv` 로 broadcast. 모든 robot 이 그 시점에
        # 동일 값 보관 → 통신 단절 중에도 같은 점으로 모일 수 있음.
        self.next_rv_point = None

        # 맵 교환 관련
        self.last_merge_time = 0.0
        self.in_comm_robots = set()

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

        # cluster_center 도착 후 360° spin 용 cmd_vel publisher.
        # Nav2 가 cmd_vel 을 publish 하는 동안 동시 publish 하면 충돌하므로,
        # nav goal 종료(_goal_result_cb 도착 분기) 이후에만 spin tick 이 publish.
        self.cmd_vel_pub = self.create_publisher(Twist, f'/{self.ns}/cmd_vel', 10)
        self._current_nav_reason = None  # 마지막 _navigate_to 의 reason 보관
        self._spin_end_time = None       # spin 종료 sim time. None 이면 spin 비활성.

        self.nav_client = ActionClient(self, NavigateToPose, f'/{self.ns}/navigate_to_pose')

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

        now = _time.time()
        if (now - self.last_merge_time) < MERGE_COOLDOWN:
            return
        self.last_merge_time = now
        participants = sorted([self.robot_id] + list(self.in_comm_robots))
        if participants[0] == self.robot_id:
            self._run_kmeans_and_assign(participants)

    def _rv_command_cb(self, msg: Bool):
        if not msg.data or self.state != 'EXPLORE':
            return
        self.state = 'RENDEZVOUS'
        self.rv_start_time = self.get_clock().now()
        self.rv_arrived = False
        self.rv_arrived_time = None
        self._rv_retry_count = 0  # 새 RENDEZVOUS 사이클 — 재시도 카운터 초기화
        # spin 진행 중이면 강제 종료 + 정지 명령 1회 publish. RENDEZVOUS 이동과
        # spin 의 cmd_vel publish 가 동시에 흐르면 충돌.
        if self._spin_end_time is not None:
            self._spin_end_time = None
            self.cmd_vel_pub.publish(Twist())  # angular.z=0, linear.x=0 정지

        # 1차: 전체 만남 시점에 합의된 next_rv_point 사용 (모든 robot 동일 값).
        # 2차 fallback: cluster_info 가 한 번도 없었으면 대기만.
        if self.next_rv_point is not None:
            rv_point = self.next_rv_point
            source = 'sync'
        elif self.last_cluster_centers and self.last_cluster_sizes:
            # 첫 전체 만남 전. 자기 cluster_info 로 임시 계산 (robot 별 불일치 가능).
            if self.merged_info is not None:
                res = self.merged_info.resolution
                ox = self.merged_info.origin.position.x
                oy = self.merged_info.origin.position.y
                map_data = self.merged_map
            else:
                res, ox, oy, map_data = 0.05, 0.0, 0.0, None
            rv_point = self.rv_manager.compute_rendezvous_point(
                self.last_cluster_centers, self.last_cluster_sizes,
                map_data=map_data, resolution=res, origin_x=ox, origin_y=oy)
            source = 'local'
        else:
            self.rv_target = None
            self._cancel_goal()
            self.get_logger().warn(
                f'[{self.ns}] 랑데뷰 명령 수신 → RENDEZVOUS, cluster_info 없음 (대기만)')
            return

        self.rv_target = rv_point
        self.get_logger().info(
            f'[{self.ns}] 랑데뷰 명령 수신 → RENDEZVOUS, target ({rv_point[0]:.2f}, {rv_point[1]:.2f}) [{source}]')

        # 진행 중 frontier goal 취소 후 가중 중심으로 새 goal
        self._cancel_goal()
        self._navigate_to(rv_point, reason='rendezvous')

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
        if self.local_map is None or self.local_info is None:
            return
        # GT 보정 origin 으로 broadcast — 수신 측은 origin 그대로 신뢰 가능.
        corrected, ok = self._gt_corrected_info(self.local_info)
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
        msg.data = self.local_map.flatten().tolist()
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

        # 3) K-means — valid_pids 길이로 클러스터 수 결정, seed 일관
        planner = ExplorationPlanner(
            num_robots=len(valid_pids), seed=self.kmeans_seed)
        zones = planner.kmeans_partition(
            self.merged_map, res, ox, oy, robot_positions)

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

    # ══════════════════════════════════════════════════════════
    # FSM
    # ══════════════════════════════════════════════════════════

    def _tick(self):
        self._publish_rv_marker()   # 랑데부 지점 마커 갱신 (rv_target/next_rv_point 없으면 DELETE)
        if self.state == 'INIT_SCAN':
            elapsed = (self.get_clock().now() - self.init_scan_start).nanoseconds / 1e9
            if elapsed > 8.0:
                self.state = 'EXPLORE'
                self.get_logger().info(f'[{self.ns}] INIT_SCAN → EXPLORE')
                msg = String()
                msg.data = 'EXPLORE'
                self.state_pub.publish(msg)
        elif self.state == 'RENDEZVOUS':
            rv_elapsed = (self.get_clock().now() - self.rv_start_time).nanoseconds / 1e9

            # 도착 + 다른 robot 모두 통신 거리 안 → 통신 시간 5s sim 대기 후 복귀
            self._monitor_comm()  # my_pose + in_comm_robots 갱신
            if self.rv_target is not None and not self.rv_arrived:
                dist_to_rv = math.hypot(self.my_x - self.rv_target[0],
                                        self.my_y - self.rv_target[1])
                if dist_to_rv < 1.0:
                    self.rv_arrived = True
                    self.rv_arrived_time = self.get_clock().now()
                    self.get_logger().info(
                        f'[{self.ns}] 랑데뷰 지점 도착 — 통신 대기')

            if self.rv_arrived and self.rv_arrived_time is not None:
                comm_elapsed = (self.get_clock().now() - self.rv_arrived_time).nanoseconds / 1e9
                all_met = len(self.in_comm_robots) >= (self.num_robots - 1)
                if all_met and comm_elapsed > 5.0:
                    self.state = 'EXPLORE'
                    self.get_logger().info(
                        f'[{self.ns}] 통신 완료 → EXPLORE 복귀 (만남 {len(self.in_comm_robots) + 1}대)')
                    self.rv_target = None
                    self.rv_arrived = False
                    return

            if rv_elapsed > RENDEZVOUS_TIMEOUT:
                # N회 초과 시 EXPLORE 복귀 (무한 재시도 방지)
                if self._rv_retry_count >= RV_MAX_RETRY:
                    self.state = 'EXPLORE'
                    self._cancel_goal()  # stale rendezvous goal 취소 — 안 하면 계속 주행
                    self.get_logger().warn(
                        f'[{self.ns}] 랑데뷰 재시도 {RV_MAX_RETRY}회 모두 실패 → EXPLORE 복귀')
                    self.rv_target = None
                    self.rv_arrived = False
                    return
                # 새 rv point: 자기 + 통신 가능 robot oracle pose 들의 평균
                # (도달 가능한 점일 가능성 ↑). oracle 없는 robot 은 제외.
                pts = []
                op_self = self.oracle_poses[self.robot_id]
                if op_self is not None:
                    pts.append((op_self[0], op_self[1]))
                for j in self.in_comm_robots:
                    op_j = self.oracle_poses[j]
                    if op_j is not None:
                        pts.append((op_j[0], op_j[1]))
                if not pts:
                    # oracle 정보가 전혀 없으면 재시도 불가 → EXPLORE 복귀
                    self.state = 'EXPLORE'
                    self._cancel_goal()  # stale rendezvous goal 취소 — 안 하면 계속 주행
                    self.get_logger().warn(
                        f'[{self.ns}] 랑데뷰 타임아웃 + oracle 없음 → EXPLORE 복귀')
                    self.rv_target = None
                    self.rv_arrived = False
                    return
                new_x = sum(p[0] for p in pts) / len(pts)
                new_y = sum(p[1] for p in pts) / len(pts)
                self._rv_retry_count += 1
                self.rv_target = (new_x, new_y)
                self.rv_start_time = self.get_clock().now()
                self.rv_arrived = False
                self.rv_arrived_time = None
                self.get_logger().warn(
                    f'[{self.ns}] 랑데뷰 타임아웃 → 재시도 '
                    f'{self._rv_retry_count}/{RV_MAX_RETRY}, '
                    f'new target ({new_x:.2f},{new_y:.2f})')
                self._cancel_goal()
                self._navigate_to(self.rv_target, reason='rendezvous')

        # EXPLORE 의 navigate 가 NAV_TIMEOUT 이상 결과 없이 진행 중이면
        # Nav2 BT 의 wait 무한 fallback 으로 의심 → cancel + blacklist 후 재계획.
        # RENDEZVOUS state 는 자체 RENDEZVOUS_TIMEOUT 으로 처리하므로 제외.
        if (self.state == 'EXPLORE' and self.navigating
                and self.nav_start_time is not None):
            nav_elapsed = (self.get_clock().now() - self.nav_start_time).nanoseconds / 1e9
            if nav_elapsed > NAV_TIMEOUT:
                stuck_goal = self.current_goal
                self.get_logger().warn(
                    f'[{self.ns}] navigate timeout ({nav_elapsed:.1f}s) → cancel + blacklist '
                    f'(goal={stuck_goal})')
                if stuck_goal is not None:
                    key = (round(stuck_goal[0], 1), round(stuck_goal[1], 1))
                    self.failed_goals[key] = _time.time() + BLACKLIST_TTL
                self._cancel_goal()

    # ══════════════════════════════════════════════════════════
    # Frontier 계획 (local_map 기반)
    # ══════════════════════════════════════════════════════════

    def _plan(self):
        if self.state != 'EXPLORE':
            return
        # spin 중에는 새 goal 발사 X (cmd_vel 충돌 방지). spin 종료되면 자연 통과.
        if (self._spin_end_time is not None
                and self.get_clock().now() < self._spin_end_time):
            return
        if self.local_map is None or self.local_info is None:
            return
        if self.navigating:
            if self.current_goal is not None:
                self._check_goal_validity()
            return

        # zone_cells (K-means 할당된 자기 영역) 안의 frontier 만 우선 사용.
        # zone_cells 는 unknown 셀 집합 — frontier 의 4-이웃이 (a) bounds 안,
        # (b) 현재 local_map 에서 unknown(==-1), (c) zone_cells 멤버 — 3가지를
        # 동시에 만족해야 "자기 zone 쪽으로 확장 가능한 frontier" 로 본다.
        # bounds 없으면 음수 인덱스 wrap-around, unknown 검사 없으면 다른 robot
        # 이 이미 탐사해 known 이 된 stale zone_cells 로 오검출.
        # zone_cells 는 oracle merged_map 기준 (row, col), local_map 도 같은
        # oracle origin/resolution 이라 변환 불필요. K-means 전이거나 자기 zone
        # 안에 해당 frontier 가 없으면 전체로 fallback.
        h, w = self.local_map.shape
        grid_frontiers_all = self.frontier_detector.detect(self.local_map)
        if self.zone_cells:
            grid_frontiers = []
            for (r, c) in grid_frontiers_all:
                in_zone = False
                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < h and 0 <= nc < w:
                        if (self.local_map[nr, nc] == -1
                                and (nr, nc) in self.zone_cells):
                            in_zone = True
                            break
                if in_zone:
                    grid_frontiers.append((r, c))
            if not grid_frontiers:
                grid_frontiers = grid_frontiers_all  # fallback
        else:
            grid_frontiers = grid_frontiers_all  # K-means 아직 안 됨 — 전체

        if not grid_frontiers:
            self.get_logger().info(f'[{self.ns}] Frontier 없음')
            return

        res = self.local_info.resolution
        ox = self.local_info.origin.position.x
        oy = self.local_info.origin.position.y

        world_f = self.frontier_detector.to_world(grid_frontiers, res, ox, oy)
        margin = 1   # 큰 환경의 초기 narrow local_map (10~20셀폭) 에서도 frontier 후보 살리기
        world_f = [
            (wx, wy) for (wx, wy) in world_f
            if margin <= int((wy - oy) / res) < h - margin
            and margin <= int((wx - ox) / res) < w - margin
        ]
        if not world_f:
            return

        active_bl = self._get_active_blacklist()
        world_f_filtered = [
            (wx, wy) for (wx, wy) in world_f
            if (round(wx, 1), round(wy, 1)) not in active_bl
        ]
        if not world_f_filtered:
            self.failed_goals.clear()
            world_f_filtered = world_f

        self._publish_frontier_markers(world_f_filtered)
        self.current_frontiers = world_f_filtered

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
                ck_key = (round(c_k[0], 1), round(c_k[1], 1))
                if (ck_key not in active_bl
                        and math.hypot(self.my_x - c_k[0],
                                       self.my_y - c_k[1]) > 1.5):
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

        # A* 도달 가능성 확인 + 시각화 path publish. 실패 시 target 좌표를 key 로
        # blacklist 추가 후 return — frontier/cluster 동일 처리.
        grid = np.zeros_like(self.local_map, dtype=np.uint8)
        grid[self.local_map > 50] = 1
        start = (int((self.my_y - oy) / res), int((self.my_x - ox) / res))
        goal = (int((target[1] - oy) / res), int((target[0] - ox) / res))
        if not (0 <= start[0] < h and 0 <= start[1] < w
                and 0 <= goal[0] < h and 0 <= goal[1] < w):
            return
        path = astar(grid, start, goal)
        if not path:
            key = (round(target[0], 1), round(target[1], 1))
            self.failed_goals[key] = _time.time() + BLACKLIST_TTL
            return
        astar_world = grid_path_to_world(path, res, ox, oy)
        self.astar_path = astar_world
        self._publish_astar_path(astar_world)

        self._navigate_to(target, reason=target_reason)

    def _check_goal_validity(self):
        if self.local_map is None or self.current_goal is None:
            return
        res = self.local_info.resolution
        ox = self.local_info.origin.position.x
        oy = self.local_info.origin.position.y
        h, w = self.local_map.shape
        gx, gy = self.current_goal
        gc = int((gx - ox) / res)
        gr = int((gy - oy) / res)
        if 0 <= gr < h and 0 <= gc < w:
            has_unknown = False
            for dr in range(-5, 6):
                for dc in range(-5, 6):
                    nr, nc = gr + dr, gc + dc
                    if 0 <= nr < h and 0 <= nc < w:
                        if self.local_map[nr, nc] == -1:
                            has_unknown = True
                            break
                if has_unknown:
                    break
            if not has_unknown:
                self._cancel_goal()
                self.get_logger().info(f'[{self.ns}] 목표 이미 탐사됨 → 재계획')

    # ══════════════════════════════════════════════════════════
    # Nav2 이동
    # ══════════════════════════════════════════════════════════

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

    def _spin_tick(self):
        """cluster_center 도착 후 360° spin — SPIN_DURATION 동안 angular.z 만 publish.

        _spin_end_time 이 None 이면 아무 동작 안 함. 활성 중에는 0.1s 주기로
        angular.z 명령을 cmd_vel 에 publish. 종료 시점에 한 번 정지 명령 publish.
        """
        if self._spin_end_time is None:
            return
        now = self.get_clock().now()
        if now < self._spin_end_time:
            msg = Twist()
            msg.angular.z = SPIN_ANGULAR_Z
            self.cmd_vel_pub.publish(msg)
        else:
            stop = Twist()  # 모든 필드 0 — 정지
            self.cmd_vel_pub.publish(stop)
            self._spin_end_time = None
            self.get_logger().info(f'[{self.ns}] [CLUSTER_SPIN] 완료')

    # ══════════════════════════════════════════════════════════
    # 유틸리티
    # ══════════════════════════════════════════════════════════

    def _get_active_blacklist(self) -> set:
        now = _time.time()
        expired = [k for k, t in self.failed_goals.items() if now >= t]
        for k in expired:
            del self.failed_goals[k]
        return set(self.failed_goals.keys())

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
            m.scale.x = m.scale.y = 0.6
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
