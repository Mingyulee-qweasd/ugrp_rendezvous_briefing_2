"""
simulation/virtual_simulator.py

[Phase 1 Oracle 가정]
시뮬레이션 환경이므로 시뮬레이터가 publish 하는 /oracle_pose/<ns>(PoseStamped,
frame_id=map) 는 ground-truth. allocation·평가 모두 이 GT pose 기반으로 동작.
통신 단절 framing 은 shared_map 교환에만 적용.

Gazebo 없이 가상 환경에서 멀티로봇 시뮬레이션.
LiDAR, odom, TF, /clock 퍼블리시.

Map: ROS map_server 호환 yaml + PGM 로 로드. yaml 의 `image`, `resolution`,
`origin`, `occupied_thresh` 사용. grid size 와 world 좌표계는 PGM 에서 동적 결정.
"""
#!/usr/bin/env python3
import os
import math
import yaml as _yaml
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped, Twist, PoseStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from PIL import Image
import json
from std_msgs.msg import String, Float32
from multi_explorer.simulation.scenario_loader import ScenarioLoader

DEFAULT_MAP_YAML = '/ros2_ws/src/multi_explorer/maps/turtlebot3_house2.yaml'
DEFAULT_SCENARIO_CONFIG = '/ros2_ws/src/multi_explorer/config/scenario_tasks.yaml'

ROBOT_SPEED = 0.26
LIDAR_RANGE = 4.0
LIDAR_RAYS = 360
UPDATE_HZ = 20.0
NUM_ROBOTS = 4   # 활성 로봇 수 토글(3↔4) — launch N_ROBOTS 와 일치
ROBOT_NS = ['tb3_0', 'tb3_1', 'tb3_2', 'tb3_3']
# PGM grid 중심이 world (0, 0) 이 되도록 e7_1.yaml origin 을 (-25,-25) 로 세팅함.
# robot 시작은 그 중심 근처 free 영역 (PGM grid 500,500 = world 0,0). 모두 COMM_RANGE(3m) 안.
ROBOT_STARTS = [(-0.05, 0.4), (0.55, 0.4), (0.25, 0.4), (0.85, 0.4)]
MIN_ROBOT_SEP = 0.25   # 로봇 중심 간 최소 거리(m) — 서로 통과/병합 방지. TASK_ARRIVE_DIST(1.0)
                       # 보다 작아 rendezvous·coalition(가까이 모임)은 안 깨진다.


def _load_map(yaml_path):
    """ROS map_server 호환 yaml + PGM 로드.

    Returns:
        wall_grid (H, W) uint8 — 1=wall, 0=free. row 0 = world Y 최소 (flipud 적용).
        resolution (float)
        origin_x, origin_y (float) — world 좌표계의 grid (0, 0) 위치.
    """
    with open(yaml_path) as f:
        meta = _yaml.safe_load(f)
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta['image'])
    im = Image.open(pgm_path)
    arr = np.array(im, dtype=np.uint8)
    # PIL row 0 = image top. ROS map_server 의 yaml origin 은 image 좌하단 world 좌표.
    # numpy array 의 row 가 world Y 와 같은 방향이 되도록 flip Y.
    arr = np.flipud(arr)
    # ROS map_server convention (negate=0):
    #   pixel < (1 - occ_thresh) * 255  → occupied (wall)
    #   pixel > (1 - free_thresh) * 255 → free
    #   그 사이                          → unknown
    # sim 은 binary (wall vs free). unknown 셀은 sim 에서 wall 로 처리 → robot 통과 불가.
    # 즉 "free 인 것만 free, 나머지(wall+unknown) 모두 wall".
    free_thresh = float(meta.get('free_thresh', 0.196))
    wall = (arr < (1.0 - free_thresh) * 255.0).astype(np.uint8)
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    return wall, float(meta['resolution']), float(origin[0]), float(origin[1])


class VirtualRobot:
    def __init__(self, x, y, robot_id):
        self.x = x
        self.y = y
        self.theta = 0.0
        self.id = robot_id
        self.vx = 0.0
        self.vtheta = 0.0
        self.battery = 100.0            # 현재 배터리 (%) — Node __init__ 에서 capacity 로 재설정
        self.cumulative_distance = 0.0  # 누적 이동거리 (m) — calibration 용


class VirtualSimulator(Node):
    def __init__(self):
        super().__init__('virtual_simulator')

        self.declare_parameter('map_yaml', DEFAULT_MAP_YAML)
        yaml_path = self.get_parameter('map_yaml').get_parameter_value().string_value
        self.map_grid, self.resolution, self.origin_x, self.origin_y = _load_map(yaml_path)
        self.grid_h, self.grid_w = self.map_grid.shape
        self.get_logger().info(
            f'Map 로드: {yaml_path}  shape={self.map_grid.shape}  '
            f'res={self.resolution}  origin=({self.origin_x}, {self.origin_y})  '
            f'world={self.grid_w * self.resolution:.1f}m x {self.grid_h * self.resolution:.1f}m')

        self.robots = [VirtualRobot(x, y, i)
                       for i, (x, y) in enumerate(ROBOT_STARTS[:NUM_ROBOTS])]
        self.tf_broadcaster = TransformBroadcaster(self)
        self._sim_time = 0.0

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.scan_pubs = [self.create_publisher(LaserScan, f'/{ns}/scan', 10)
                          for ns in ROBOT_NS[:NUM_ROBOTS]]
        self.odom_pubs = [self.create_publisher(Odometry, f'/{ns}/odom', 10)
                          for ns in ROBOT_NS[:NUM_ROBOTS]]
        self.oracle_pubs = [self.create_publisher(PoseStamped, f'/oracle_pose/{ns}', 10)
                            for ns in ROBOT_NS[:NUM_ROBOTS]]
        self.marker_pub = self.create_publisher(MarkerArray, '/robot_markers', 10)

        # Ground-truth world map publish (RViz 확인용, transient_local)
        world_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE)
        self.world_map_pub = self.create_publisher(OccupancyGrid, '/world_map', world_qos)
        self._publish_world_map()

        # Oracle 누적 local map (per-robot, SLAM 대체). robot_agent 가 구독.
        # -1=unknown, 0=free, 100=occupied. world map 과 동일 크기/origin/resolution.
        self.oracle_map_pubs = [
            self.create_publisher(OccupancyGrid, f'/oracle_local_map/{ns}', world_qos)
            for ns in ROBOT_NS[:NUM_ROBOTS]]
        self.oracle_maps = [
            np.full((self.grid_h, self.grid_w), -1, dtype=np.int8)
            for _ in range(NUM_ROBOTS)]
        # 5Hz publish throttle (UPDATE_HZ=20Hz → 4 tick 마다)
        self._oracle_map_tick = 0

        self.cmd_subs = [
            self.create_subscription(Twist, f'/{ns}/cmd_vel',
                                     lambda msg, i=i: self._cmd_cb(msg, i), 10)
            for i, ns in enumerate(ROBOT_NS[:NUM_ROBOTS])]

        # ── Task allocation 시나리오 (omniscient GT) ──────────────────
        self.declare_parameter('scenario_config', DEFAULT_SCENARIO_CONFIG)
        scen_path = self.get_parameter('scenario_config').get_parameter_value().string_value
        self._scenario = ScenarioLoader(scen_path).load()
        self.world_tasks = self._scenario['tasks']            # 전체 속성 (GT)
        self.detect_range = float(self._scenario['detection']['range'])
        self.deadline_mode = self._scenario['deadline']['mode']

        # ── 배터리 모델 (MVP: 계산·발행·표시만, 거동 무영향) ──
        # 이동거리 비례 소모 + PERFORM_TASK 중 시간 기반 가속 소모.
        batt = self._scenario.get('battery', {})
        self.batt_capacity = float(batt.get('capacity', 100.0))
        self.batt_k_move = float(batt.get('drain_per_meter', 1.0))
        self.batt_k_task = float(batt.get('drain_task_per_sec', 0.5))
        for robot in self.robots:
            robot.battery = self.batt_capacity
        self.robot_state = ['INIT_SCAN'] * NUM_ROBOTS   # /{ns}/agent_state 최신값 (performing 판정용)
        self._battery_tick = 0
        self._last_batt_log = 0.0
        self.battery_pubs = [self.create_publisher(Float32, f'/{ns}/battery', 10)
                             for ns in ROBOT_NS[:NUM_ROBOTS]]
        for i, ns in enumerate(ROBOT_NS[:NUM_ROBOTS]):
            self.create_subscription(String, f'/{ns}/agent_state',
                                     lambda m, i=i: self._agent_state_cb(m, i), 10)
        self.task_discovered = {}    # task_id -> 팀 최초 발견 sim-time
        self.task_done = {}          # task_id -> 완료 sim-time
        self._robot_detected = [set() for _ in range(NUM_ROBOTS)]  # 로봇별 발행済(최초 로그용)
        # /detected_tasks 는 volatile QoS — 시작 직후(t≈0.1) 발견을 한 번만 쏘면 아직
        # 구독 연결 전인 task_manager·robot_agent 가 놓친다(시작점 근처 task 영구 유실).
        # → 발견 후에도 범위 안·미완료인 동안 주기적으로 재발행해 늦은 구독자도 받게 함.
        self._detect_last_pub = {}   # (robot_id, task_id) -> 마지막 발행 sim-time
        self.detect_republish_period = 4.0   # 재발행 주기(초)
        self._task_marker_tick = 0
        # GT(시각화·평가 전용). 로봇은 /world_tasks·/task_markers 미구독.
        self.world_tasks_pub = self.create_publisher(String, '/world_tasks', world_qos)
        self.detected_task_pubs = [
            self.create_publisher(String, f'/{ns}/detected_tasks', 10)
            for ns in ROBOT_NS[:NUM_ROBOTS]]
        self.task_marker_pub = self.create_publisher(MarkerArray, '/task_markers', world_qos)
        self.create_subscription(String, '/task_status', self._task_status_cb, 10)
        self._validate_task_positions()
        self._publish_world_tasks()

        self.create_timer(1.0 / UPDATE_HZ, self.update)
        self.get_logger().info(
            f'Virtual Simulator 시작 — {NUM_ROBOTS}대, task {len(self.world_tasks)}개 '
            f'(deadline mode={self.deadline_mode}, detect={self.detect_range}m)')

    def _publish_world_map(self):
        """PGM 의 ground-truth grid 를 OccupancyGrid 로 한 번 publish (RViz 확인용)."""
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.resolution = float(self.resolution)
        msg.info.width = int(self.grid_w)
        msg.info.height = int(self.grid_h)
        msg.info.origin.position.x = float(self.origin_x)
        msg.info.origin.position.y = float(self.origin_y)
        msg.info.origin.orientation.w = 1.0
        data = np.where(self.map_grid == 1, 100, 0).astype(np.int8).flatten().tolist()
        msg.data = data
        self.world_map_pub.publish(msg)
        self.get_logger().info(f'/world_map publish — {self.grid_w}x{self.grid_h}')

    def _cmd_cb(self, msg, robot_id):
        self.robots[robot_id].vx = msg.linear.x
        self.robots[robot_id].vtheta = msg.angular.z

    def _w2g(self, wx, wy):
        """World (wx, wy) → grid (row, col). yaml origin 기준."""
        col = int((wx - self.origin_x) / self.resolution)
        row = int((wy - self.origin_y) / self.resolution)
        return (np.clip(row, 0, self.grid_h - 1),
                np.clip(col, 0, self.grid_w - 1))

    def _robot_blocked(self, robot, nx, ny):
        """로봇 간 충돌 없음(항상 통과). 의도적 비활성화 — 이유:
        로봇은 _lidar(벽 map_grid만 raycast)·Nav2(obstacle_layer=자기 scan)에서 *서로 투명*이라
        Nav2는 다른 로봇을 피하지 않는다. 그런데 MIN_ROBOT_SEP만 sim 이동에서 로봇을 물리적으로
        막으면 → Nav2가 '통과하라' 짠 경로를 sim이 막아 STUCK(랑데부 집결·coalition 수렴 상호막힘).
        이는 일관성 없는 반쪽 조치였다. allocation testbed로서 로봇 간 충돌은 추상화(점 취급);
        벽 충돌·LiDAR·벽 슬라이딩은 그대로 모델링. → 로봇을 LiDAR·Nav2와 일관되게 서로 ghost로."""
        return False

    def update(self):
        dt = 1.0 / UPDATE_HZ
        self._sim_time += dt
        clock_msg = Clock()
        clock_msg.clock.sec = int(self._sim_time)
        clock_msg.clock.nanosec = int((self._sim_time % 1.0) * 1e9)
        self.clock_pub.publish(clock_msg)

        self._oracle_map_tick = (self._oracle_map_tick + 1) % 4
        do_oracle_map = (self._oracle_map_tick == 0)

        for robot in self.robots:
            prev_x, prev_y = robot.x, robot.y
            if robot.battery <= 0.0:        # 배터리 사망 → 작동 불가(잔여 cmd_vel 무시)
                robot.vx = 0.0
                robot.vtheta = 0.0
            robot.theta += robot.vtheta * dt
            nx = robot.x + robot.vx * math.cos(robot.theta) * dt
            ny = robot.y + robot.vx * math.sin(robot.theta) * dt
            r, c = self._w2g(nx, ny)
            if self.map_grid[r, c] == 0 and not self._robot_blocked(robot, nx, ny):
                robot.x = nx
                robot.y = ny
            else:
                # 벽 슬라이딩: 대각 이동이 막히면 X축/Y축 단독 이동을 시도(벽 따라 미끄러짐).
                # 점-충돌 hard-stop(스치기만 해도 완전정지) 완화 → 벽·좁은문 옆 STUCK 감소.
                # 실제 로봇처럼 벽에 비스듬히 닿아도 접선 방향으론 계속 전진.
                rx, cx = self._w2g(nx, robot.y)
                ry, cy = self._w2g(robot.x, ny)
                if self.map_grid[rx, cx] == 0 and not self._robot_blocked(robot, nx, robot.y):
                    robot.x = nx
                elif self.map_grid[ry, cy] == 0 and not self._robot_blocked(robot, robot.x, ny):
                    robot.y = ny
            self._update_battery(robot, prev_x, prev_y, dt)   # 실제 이동거리·performing 반영
            self._lidar(robot)
            self._tf(robot)
            self._odom(robot)
            self._oracle(robot)
            self._detect_tasks(robot)
            if do_oracle_map:
                self._oracle_local_map(robot)
        self._markers()
        self._battery_tick = (self._battery_tick + 1) % 4   # ~5Hz
        if self._battery_tick == 0:
            self._publish_battery()
        self._task_marker_tick = (self._task_marker_tick + 1) % 10  # ~2Hz
        if self._task_marker_tick == 0:
            self._publish_task_markers()

    def _lidar(self, robot):
        angle_min = -math.pi
        angle_inc = 2 * math.pi / LIDAR_RAYS
        angles = robot.theta + np.linspace(angle_min, math.pi, LIDAR_RAYS, endpoint=False)
        step = max(self.resolution, 0.05)
        distances = np.arange(0.1, LIDAR_RANGE, step)
        cos_a = np.cos(angles)[:, None]
        sin_a = np.sin(angles)[:, None]
        rx = robot.x + distances[None, :] * cos_a
        ry = robot.y + distances[None, :] * sin_a
        cols = np.clip(((rx - self.origin_x) / self.resolution).astype(int),
                       0, self.grid_w - 1)
        rows = np.clip(((ry - self.origin_y) / self.resolution).astype(int),
                       0, self.grid_h - 1)
        hit_mask = self.map_grid[rows, cols] == 1
        first_hit = np.argmax(hit_mask, axis=1)
        any_hit = hit_mask.any(axis=1)
        ranges = np.where(any_hit, distances[first_hit], LIDAR_RANGE).tolist()
        scan = LaserScan()
        scan.header.stamp = self._ros_time()
        scan.header.frame_id = f'{ROBOT_NS[robot.id]}/base_scan'
        scan.angle_min = angle_min
        scan.angle_max = math.pi
        scan.angle_increment = angle_inc
        scan.range_min = 0.1
        scan.range_max = LIDAR_RANGE
        scan.ranges = ranges
        self.scan_pubs[robot.id].publish(scan)

    def _tf(self, robot):
        ns = ROBOT_NS[robot.id]
        now = self._ros_time()
        transforms = []

        t2 = TransformStamped()
        t2.header.stamp = now
        t2.header.frame_id = f'{ns}/odom'
        t2.child_frame_id = f'{ns}/base_footprint'
        t2.transform.translation.x = robot.x
        t2.transform.translation.y = robot.y
        t2.transform.rotation.z = math.sin(robot.theta / 2)
        t2.transform.rotation.w = math.cos(robot.theta / 2)
        transforms.append(t2)

        t3 = TransformStamped()
        t3.header.stamp = now
        t3.header.frame_id = f'{ns}/base_footprint'
        t3.child_frame_id = f'{ns}/base_scan'
        t3.transform.rotation.w = 1.0
        transforms.append(t3)

        self.tf_broadcaster.sendTransform(transforms)

    def _odom(self, robot):
        ns = ROBOT_NS[robot.id]
        msg = Odometry()
        msg.header.stamp = self._ros_time()
        msg.header.frame_id = f'{ns}/odom'
        msg.child_frame_id = f'{ns}/base_footprint'
        msg.pose.pose.position.x = robot.x
        msg.pose.pose.position.y = robot.y
        msg.pose.pose.orientation.z = math.sin(robot.theta / 2)
        msg.pose.pose.orientation.w = math.cos(robot.theta / 2)
        msg.twist.twist.linear.x = robot.vx
        msg.twist.twist.angular.z = robot.vtheta
        self.odom_pubs[robot.id].publish(msg)

    def _oracle(self, robot):
        msg = PoseStamped()
        msg.header.stamp = self._ros_time()
        msg.header.frame_id = 'map'
        msg.pose.position.x = robot.x
        msg.pose.position.y = robot.y
        msg.pose.orientation.z = math.sin(robot.theta / 2)
        msg.pose.orientation.w = math.cos(robot.theta / 2)
        self.oracle_pubs[robot.id].publish(msg)

    def _oracle_local_map(self, robot):
        angles = robot.theta + np.linspace(-math.pi, math.pi, LIDAR_RAYS, endpoint=False)
        step = max(self.resolution, 0.05)
        distances = np.arange(0.1, LIDAR_RANGE, step)
        cos_a = np.cos(angles)[:, None]
        sin_a = np.sin(angles)[:, None]
        rx = robot.x + distances[None, :] * cos_a
        ry = robot.y + distances[None, :] * sin_a
        cols = np.clip(((rx - self.origin_x) / self.resolution).astype(int),
                       0, self.grid_w - 1)
        rows = np.clip(((ry - self.origin_y) / self.resolution).astype(int),
                       0, self.grid_h - 1)
        hit_mask = self.map_grid[rows, cols] == 1
        first_hit = np.argmax(hit_mask, axis=1)
        any_hit = hit_mask.any(axis=1)

        # Free path: hit 이전 모든 d. any_hit=False ray 는 0.1m~LIDAR_RANGE 전부 free.
        d_idx = np.arange(distances.size)
        free_mask = d_idx[None, :] < first_hit[:, None]
        free_mask[~any_hit, :] = True

        # Occupied: any_hit=True ray 의 first_hit 위치만
        occ_rays = np.where(any_hit)[0]
        occ_d = first_hit[occ_rays]

        # 우선순위 unknown(-1) < free(0) < occupied(100):
        # free 는 unknown 위에만 (occupied → free 전환 차단), occupied 는 무조건.
        omap = self.oracle_maps[robot.id]
        if free_mask.any():
            f_rows = rows[free_mask]
            f_cols = cols[free_mask]
            unk = omap[f_rows, f_cols] == -1
            omap[f_rows[unk], f_cols[unk]] = 0
        if occ_rays.size > 0:
            o_rows = rows[occ_rays, occ_d]
            o_cols = cols[occ_rays, occ_d]
            omap[o_rows, o_cols] = 100

        msg = OccupancyGrid()
        msg.header.stamp = self._ros_time()
        msg.header.frame_id = 'map'
        msg.info.resolution = float(self.resolution)
        msg.info.width = int(self.grid_w)
        msg.info.height = int(self.grid_h)
        msg.info.origin.position.x = float(self.origin_x)
        msg.info.origin.position.y = float(self.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = omap.flatten().tolist()
        self.oracle_map_pubs[robot.id].publish(msg)

    def _markers(self):
        colors = [(1, 0, 0), (0, 0, 1), (0, 1, 0)]
        arr = MarkerArray()
        for robot in self.robots:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self._ros_time()
            m.ns = 'robots'; m.id = robot.id
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = robot.x
            m.pose.position.y = robot.y
            m.pose.position.z = 0.1
            m.scale.x = m.scale.y = 0.3
            m.scale.z = 0.2
            c = colors[robot.id % len(colors)]
            if robot.battery <= 0.0:
                c = (0.4, 0.4, 0.4)   # 배터리 사망 → 회색
            m.color.r = float(c[0]); m.color.g = float(c[1])
            m.color.b = float(c[2]); m.color.a = 1.0
            arr.markers.append(m)

            # 배터리 % 텍스트 (로봇 위, 레벨별 색)
            txt = Marker()
            txt.header.frame_id = 'map'
            txt.header.stamp = self._ros_time()
            txt.ns = 'battery'; txt.id = robot.id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = robot.x
            txt.pose.position.y = robot.y
            txt.pose.position.z = 0.6
            txt.scale.z = 0.25
            br, bg, bb = self._battery_color(robot.battery)
            txt.color.r = br; txt.color.g = bg; txt.color.b = bb; txt.color.a = 1.0
            txt.text = (f'{ROBOT_NS[robot.id]} DEAD' if robot.battery <= 0.0
                        else f'{ROBOT_NS[robot.id]} {robot.battery:.0f}%')
            arr.markers.append(txt)
        self.marker_pub.publish(arr)

    def _battery_color(self, level):
        """배터리 레벨(%) → RViz 텍스트 색. 초록>50, 노랑 20–50, 빨강<20."""
        pct = level / max(1e-6, self.batt_capacity) * 100.0
        if pct > 50.0:
            return (0.1, 0.9, 0.1)
        if pct > 20.0:
            return (1.0, 0.85, 0.0)
        return (1.0, 0.1, 0.1)

    def _agent_state_cb(self, msg, rid):
        """로봇 FSM 상태 최신값 보관 (PERFORM_TASK 가속 소모 판정용)."""
        self.robot_state[rid] = msg.data

    def _update_battery(self, robot, prev_x, prev_y, dt):
        """이동거리 비례 + PERFORM_TASK 중 시간 기반 가속 소모. clamp[0, capacity]."""
        d_move = math.hypot(robot.x - prev_x, robot.y - prev_y)  # 충돌로 못 움직이면 0
        robot.cumulative_distance += d_move
        drain = self.batt_k_move * d_move
        if self.robot_state[robot.id] == 'PERFORM_TASK':
            drain += self.batt_k_task * dt
        robot.battery = max(0.0, min(self.batt_capacity, robot.battery - drain))

    def _publish_battery(self):
        """per-robot 배터리(%) 발행 + 주기적 calibration 로그(배터리·누적 이동거리)."""
        for i, robot in enumerate(self.robots):
            msg = Float32()
            msg.data = float(robot.battery)
            self.battery_pubs[i].publish(msg)
        if self._sim_time - self._last_batt_log >= 10.0:
            self._last_batt_log = self._sim_time
            summ = {ROBOT_NS[r.id]: (round(r.battery, 1), round(r.cumulative_distance, 1))
                    for r in self.robots}
            self.get_logger().info(
                f'[BATTERY] t={self._sim_time:.0f}s (배터리%, 이동m)={summ}')

    # ── Task allocation: GT 주입·발견·4-상태 시각화 (로봇 의사결정엔 미사용) ──
    def _publish_world_tasks(self):
        """전체 task GT 를 /world_tasks 로 발행 (시각화·평가 전용, latched)."""
        m = String()
        m.data = json.dumps({'tasks': self.world_tasks})
        self.world_tasks_pub.publish(m)
        self.get_logger().info(
            f'/world_tasks publish — {len(self.world_tasks)}개 (GT, 시각화·평가 전용)')

    def _validate_task_positions(self):
        """task 위치가 (1) sim free 셀이고 (2) Nav2 도달 여유(clearance)가 있는지 확인 후 경고.
        free 여도 벽에 바짝 붙으면 Nav2 inflation(0.15m)+footprint 때문에 중심을 못 보내
        도달 실패·STUCK 난다 → free 검사만으로는 거짓 안심. config 직접 편집 보호용."""
        clr = max(1, int(round(0.25 / self.resolution)))   # Nav2 standoff ≈0.25m (셀)
        for t in self.world_tasks:
            wx, wy = t['position']
            r, c = self._w2g(wx, wy)
            if self.map_grid[r, c] != 0:
                self.get_logger().warn(
                    f"[TASK_CFG] task {t['id']} 위치 ({wx:.2f},{wy:.2f}) 가 free 가 아님 "
                    f"(grid r={r},c={c}) — 로봇이 도달 못 할 수 있음. config 수정 권장.")
                continue
            sub = self.map_grid[max(0, r - clr):r + clr + 1, max(0, c - clr):c + clr + 1]
            nwall = int(sub.sum())
            if nwall > 0:
                self.get_logger().warn(
                    f"[TASK_CFG] task {t['id']} 위치 ({wx:.2f},{wy:.2f}) 가 벽에 0.25m 이내로 붙음 "
                    f"(반경 내 벽셀 {nwall}개) — Nav2 도달 어려워 STUCK 위험. 더 개방된 free 셀 권장.")

    def _task_visible(self, robot, tx, ty):
        """로봇 LiDAR 가 task(tx,ty)를 실제로 보는가: 사거리 내 + 벽 미차단(line-of-sight).
        단순 거리판정과 달리, 로봇과 task 사이에 벽이 있으면(가림) 발견하지 못한다.
        차단 판정은 GT 벽(map_grid) 기준 — 실제 LiDAR 가 물리 벽에 막히는 것과 동일.
        LiDAR 는 360°(LIDAR_RAYS)라 방위 사각지대 없음 → 방향 제약 불필요."""
        dx, dy = tx - robot.x, ty - robot.y
        dist = math.hypot(dx, dy)
        rng = min(self.detect_range, LIDAR_RANGE)   # 감지는 LiDAR 사거리를 넘을 수 없음
        if dist > rng:
            return False
        if dist < 1e-6:
            return True
        step = max(self.resolution, 0.05)
        ds = np.arange(step, dist, step)            # 로봇셀·task셀(양끝) 제외, 중간만 검사
        xs = robot.x + dx * (ds / dist)
        ys = robot.y + dy * (ds / dist)
        cols = np.clip(((xs - self.origin_x) / self.resolution).astype(int), 0, self.grid_w - 1)
        rows = np.clip(((ys - self.origin_y) / self.resolution).astype(int), 0, self.grid_h - 1)
        return not bool((self.map_grid[rows, cols] == 1).any())   # 중간에 벽 있으면 가림→불가시

    def _detect_tasks(self, robot):
        """로봇 LiDAR 가 실제로 보는(사거리 4m + 시야차단 없는) task 를 그 로봇의
        /detected_tasks 로 발행. volatile QoS 라 늦은 구독자가 놓치지 않도록, 보이는·미완료인
        동안 detect_republish_period 마다 재발행한다(최초 1회는 [SIM] 로그)."""
        for t in self.world_tasks:
            tid = t['id']
            if tid in self.task_done:
                continue
            tx, ty = t['position']
            if not self._task_visible(robot, tx, ty):   # LiDAR 로 실제 보일 때만 발견
                continue
            if tid not in self.task_discovered:
                self.task_discovered[tid] = self._sim_time
            key = (robot.id, tid)
            last = self._detect_last_pub.get(key)
            if last is not None and self._sim_time - last < self.detect_republish_period:
                continue
            self._detect_last_pub[key] = self._sim_time
            first = tid not in self._robot_detected[robot.id]
            self._robot_detected[robot.id].add(tid)
            payload = dict(t)
            payload['robot_id'] = robot.id
            payload['discovery_time'] = self.task_discovered[tid]
            payload['sim_time'] = self._sim_time
            m = String()
            m.data = json.dumps(payload)
            self.detected_task_pubs[robot.id].publish(m)
            if first:
                self.get_logger().info(
                    f"[SIM] tb3_{robot.id} 가 task {tid}({t['label']}) 발견 "
                    f"@ t={self._sim_time:.1f}")

    def _deadline_of(self, t):
        """task 의 절대 마감 sim_time. from_discovery 모드 + 미발견이면 None(마감 시계 안 돎)."""
        if self.deadline_mode == 'from_discovery':
            if t['id'] not in self.task_discovered:
                return None
            return self.task_discovered[t['id']] + t['deadline_from_discovery']
        return t['deadline_mission_start']

    def _is_failed(self, tid):
        """tid 가 이미 마감 초과(failed)인지. sim_time 단조증가라 한번 True 면 계속 True."""
        t = next((x for x in self.world_tasks if x['id'] == tid), None)
        if t is None:
            return False
        tau = self._deadline_of(t)
        return tau is not None and self._sim_time > tau

    def _task_status_cb(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if d.get('status') == 'done':
            tid = d.get('task_id')
            if tid is not None and tid not in self.task_done:
                if self._is_failed(tid):   # 마감 초과 task 는 done 으로 못 뒤집음 (failed 영속)
                    self.get_logger().info(
                        f"[SIM] task {tid} 마감 초과 → done 무시, failed 유지 "
                        f"(tb3_{d.get('robot_id')}) @ t={self._sim_time:.1f}")
                    return
                self.task_done[tid] = self._sim_time
                self.get_logger().info(
                    f"[SIM] task {tid} 완료 (tb3_{d.get('robot_id')}) @ t={self._sim_time:.1f}")

    def _task_state(self, t):
        """GT 4-상태: done | failed | discovered | undiscovered (우선순위순)."""
        tid = t['id']
        if tid in self.task_done:
            return 'done'
        tau = self._deadline_of(t)
        if tau is None:
            return 'undiscovered'          # from_discovery + 미발견 — 마감 시계 안 돎
        if self._sim_time > tau:
            return 'failed'
        return 'discovered' if tid in self.task_discovered else 'undiscovered'

    _STATE_COLOR = {
        'undiscovered': (0.5, 0.5, 0.5, 0.4),   # 회색(반투명)
        'discovered':   (1.0, 1.0, 0.0, 1.0),   # 노랑
        'done':         (0.0, 1.0, 0.0, 1.0),   # 초록
        'failed':       (1.0, 0.0, 0.0, 1.0),   # 빨강
    }

    def _publish_task_markers(self):
        """전 task 를 GT 4-상태 색으로 RViz 표시 (map 프레임 → 모든 맵 패널 상시)."""
        arr = MarkerArray()
        for t in self.world_tasks:
            st = self._task_state(t)
            cr, cg, cb, ca = self._STATE_COLOR[st]
            wx, wy = t['position']
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self._ros_time()
            m.ns = 'tasks'
            m.id = int(t['id'])
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = float(wx)
            m.pose.position.y = float(wy)
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.4
            m.scale.z = 0.3
            m.color.r = cr; m.color.g = cg; m.color.b = cb; m.color.a = ca
            arr.markers.append(m)
            txt = Marker()
            txt.header.frame_id = 'map'
            txt.header.stamp = self._ros_time()
            txt.ns = 'task_labels'
            txt.id = int(t['id'])
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(wx)
            txt.pose.position.y = float(wy)
            txt.pose.position.z = 0.55
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.3
            txt.color.r = txt.color.g = txt.color.b = 1.0
            txt.color.a = 0.9
            txt.text = f"{t['label']}:{st}"
            arr.markers.append(txt)
        self.task_marker_pub.publish(arr)

    def _ros_time(self):
        from builtin_interfaces.msg import Time
        t = Time()
        t.sec = int(self._sim_time)
        t.nanosec = int((self._sim_time % 1.0) * 1e9)
        return t


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(VirtualSimulator())
    rclpy.shutdown()
