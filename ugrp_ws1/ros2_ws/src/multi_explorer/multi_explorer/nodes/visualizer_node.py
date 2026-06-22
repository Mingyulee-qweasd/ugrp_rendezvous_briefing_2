"""
nodes/visualizer_node.py (decentralized 버전)

[Phase 1 Oracle 가정]
시뮬레이션 환경이므로 시뮬레이터가 publish하는 /oracle_pose/<ns>(PoseStamped,
frame_id=map) 는 ground-truth. allocation·평가 모두 이 GT pose 기반으로 동작.
통신 단절 framing 은 shared_map 교환에만 적용.

4패널: 각 로봇 merged_map (frontier + 경로 + A*) + 모니터링 맵
Phase 1 coverage 측정: /world_map(분모) + /tb3_X/shared_map GT 정렬 union(분자).
"""
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String, Bool, Float32
from visualization_msgs.msg import MarkerArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
import numpy as np
import os
import json
from datetime import datetime

from multi_explorer.perception.map_visualizer import MapRenderer
from multi_explorer.perception.map_merger import MapMerger


# 탐사 종료 트리거 임계 — coverage 이 이상 + 전 task done/failed 면 /exploration_done 발행
COVERAGE_DONE_PCT = 98.0
SHUTDOWN_DELAY = 8.0       # 종료 발행 후 이 시간(초) 뒤 launch 종료 (로봇 정지·마지막 스냅샷 여유)


def _task_color_state(color):
    """sim /task_markers CUBE 색 (r,g,b) → 4-상태. tolerant 매칭.

    회색(0.5,0.5,0.5)=undiscovered / 노랑(1,1,0)=discovered /
    초록(0,1,0)=done / 빨강(1,0,0)=failed.
    """
    r, g, b = color
    if r < 0.3 and g > 0.7 and b < 0.3:
        return 'done'
    if r > 0.7 and g < 0.3 and b < 0.3:
        return 'failed'
    if r > 0.7 and g > 0.7 and b < 0.3:
        return 'discovered'
    return 'undiscovered'

NUM_ROBOTS = 4   # 활성 로봇 수 토글(3↔4) — launch N_ROBOTS 와 일치
ROBOT_NS = ['tb3_0', 'tb3_1', 'tb3_2', 'tb3_3']
SAVE_ROOT = '/ros2_ws/map_outputs'  # base. 실제 저장은 run 별 하위 폴더.


class VisualizerNode(Node):
    def __init__(self):
        super().__init__('visualizer_node')

        self.renderer = MapRenderer(num_robots=NUM_ROBOTS)
        self.merger = MapMerger()

        self.robot_merged_maps = [None] * NUM_ROBOTS
        self.robot_merged_infos = [None] * NUM_ROBOTS
        self.local_maps = [None] * NUM_ROBOTS
        self.local_infos = [None] * NUM_ROBOTS

        self.robot_frontiers = [[] for _ in range(NUM_ROBOTS)]
        self.path_accum = [[] for _ in range(NUM_ROBOTS)]
        self.astar_paths = [[] for _ in range(NUM_ROBOTS)]
        self.robot_pos = [(0.0, 0.0)] * NUM_ROBOTS
        self.cluster_centers = None
        self.tasks = []  # /task_markers (GT 4-상태) — 스냅샷 오버레이용 (관찰자 전용)
        self.rv_point = None        # 선정된 랑데뷰 지점 (cluster_info 의 next_rv, 변경 전까지 유지)
        self.centers_by_robot = {}  # robot_id→center, 최근 K-means center 보관(불참 유지). zone 오버레이용.

        # 마지막으로 NUM_ROBOTS 대 전원이 통신 범위에서 만났을 때의
        # union view (각 robot 의 merged_map 을 한 번 더 합성).
        # cluster_info 의 participants 가 NUM_ROBOTS 길이일 때만 갱신.
        # 통신 단절 가정 하에서는 "robot 들이 종합으로 알 수 있었던 최대 정보".
        self.last_full_merge_map = None
        self.last_full_merge_info = None

        # run 별 폴더 — launch 시점 timestamp 로 분리.
        # ROS parameter `run_id` 로 외부 주입도 허용 (launch 가 동일 id 전달하면
        # 한 launch 안의 모든 visualizer 가 같은 폴더에 모임). 미지정 시 자체 생성.
        self.declare_parameter('run_id', '')
        run_id = self.get_parameter('run_id').get_parameter_value().string_value
        if not run_id:
            run_id = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.save_dir = os.path.join(SAVE_ROOT, f'run_{run_id}')
        os.makedirs(self.save_dir, exist_ok=True)

        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE)

        for i, ns in enumerate(ROBOT_NS):
            self.create_subscription(
                OccupancyGrid, f'/{ns}/merged_map',
                lambda msg, idx=i: self._merged_map_cb(msg, idx), map_qos)
            self.create_subscription(
                OccupancyGrid, f'/{ns}/map',
                lambda msg, idx=i: self._local_map_cb(msg, idx), 10)
            self.create_subscription(
                MarkerArray, f'/{ns}/frontiers',
                lambda msg, idx=i: self._frontier_cb(msg, idx), 10)
            self.create_subscription(
                Path, f'/{ns}/astar_path',
                lambda msg, idx=i: self._astar_cb(msg, idx), 10)
            self.create_subscription(
                Path, f'/visited_path/{ns}',
                lambda msg, idx=i: self._path_cb(msg, idx), 10)
            self.create_subscription(
                String, f'/{ns}/cluster_info',
                self._cluster_info_cb, 10)

        self.create_timer(10.0, self._save_snapshot)

        # === Phase 1 coverage 측정 (계획서 B) ===
        self._coverage_log = []
        # sim_time 기준 시작점. /clock 첫 수신 시 _init_clock_check 가 고정.
        self._exp_start_ns = None
        self._coverage_95_logged = False
        self._exploration_done_sent = False
        self._shutdown_requested = False   # 탐사 종료 후 True → main 이 spin 종료 → launch shutdown

        # 0.5s polling — get_clock().now() 가 0 이면 /clock 미수신.
        self._clock_init_timer = self.create_timer(0.5, self._init_clock_check)

        self._world_map = None
        self._world_info = None
        self._total_free = None
        # GT origin sanity 로그는 robot 별 1회만.
        self._origin_check_logged = [False] * NUM_ROBOTS
        self._res_mismatch_warned = False

        # [평가용 raw 맵] coverage 는 raw 관측(/oracle_local_map)으로 측정한다.
        # shared_map 은 이제 robot 간 merged 공유용(후처리됨)이라 평가엔 부적합 → oracle 직접 구독.
        self.robot_shared_maps = [None] * NUM_ROBOTS
        self.robot_shared_infos = [None] * NUM_ROBOTS
        for i, ns in enumerate(ROBOT_NS):
            self.create_subscription(
                OccupancyGrid, f'/oracle_local_map/{ns}',
                lambda msg, idx=i: self._shared_map_cb(msg, idx), 10)

        world_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE)
        self.create_subscription(
            OccupancyGrid, '/world_map', self._world_map_cb, world_qos)

        # GT task 마커(sim 발행) — PNG 스냅샷 오버레이용. 관찰자 전용(로봇 의사결정 무관).
        self.create_subscription(
            MarkerArray, '/task_markers', self._task_markers_cb, 10)

        # 탐사 종료 신호 (coverage≥95% + 전 task done/failed). latched (world_qos 재사용).
        self.done_pub = self.create_publisher(Bool, '/exploration_done', world_qos)
        # 전체 커버리지 % — task_manager(VLM 입력)용
        self.coverage_pub = self.create_publisher(Float32, '/coverage', 10)

        # _save_snapshot 과 별도 timer — robot_merged_maps None 이어도 coverage 기록.
        self.create_timer(10.0, self._record_coverage)

        self.get_logger().info(f'Visualizer Node (decentralized) 시작 — 저장: {self.save_dir}')

    def _merged_map_cb(self, msg, idx):
        h, w = msg.info.height, msg.info.width
        self.robot_merged_maps[idx] = np.array(msg.data, dtype=np.int8).reshape((h, w))
        self.robot_merged_infos[idx] = msg.info

    def _local_map_cb(self, msg, idx):
        h, w = msg.info.height, msg.info.width
        self.local_maps[idx] = np.array(msg.data, dtype=np.int8).reshape((h, w))
        self.local_infos[idx] = msg.info

    def _shared_map_cb(self, msg, idx):
        h, w = msg.info.height, msg.info.width
        self.robot_shared_maps[idx] = np.array(msg.data, dtype=np.int8).reshape((h, w))
        self.robot_shared_infos[idx] = msg.info

    def _world_map_cb(self, msg):
        # transient_local — 한 번만 받아 저장. total_free 는 분모로 불변.
        if self._world_map is not None:
            return
        h, w = msg.info.height, msg.info.width
        self._world_map = np.array(msg.data, dtype=np.int8).reshape((h, w))
        self._world_info = msg.info
        self._total_free = int(np.sum(self._world_map == 0))
        self.get_logger().info(
            f'[COVERAGE] /world_map 수신: {w}x{h}, total_free={self._total_free}')

    def _frontier_cb(self, msg, idx):
        pts = []
        for m in msg.markers:
            if m.action == 3:
                continue
            if m.ns == 'frontiers':
                pts.append((m.pose.position.x, m.pose.position.y))
        self.robot_frontiers[idx] = pts

    def _astar_cb(self, msg, idx):
        self.astar_paths[idx] = [(ps.pose.position.x, ps.pose.position.y)
                                  for ps in msg.poses]

    def _path_cb(self, msg, idx):
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.path_accum[idx] = pts
        if pts:
            self.robot_pos[idx] = pts[-1]

    def _cluster_info_cb(self, msg):
        try:
            data = json.loads(msg.data)
            self.cluster_centers = [tuple(c) for c in data['centers']]
            if 'next_rv' in data:
                self.rv_point = tuple(data['next_rv'])   # 전체 만남 때만 갱신, 그 외 유지
            participants = data.get('participants', [])
            # robot_id별 center 보관(참여자만 갱신 → 불참 로봇 center 유지). 부분 만남 zone 오버레이용.
            for idx, pid in enumerate(participants):
                if idx < len(self.cluster_centers):
                    self.centers_by_robot[pid] = self.cluster_centers[idx]
            if len(participants) >= 2:
                self._update_full_merge_view(participants)
        except Exception:
            pass

    def _task_markers_cb(self, msg):
        """sim 의 /task_markers (CUBE=상태색, TEXT=라벨) → 스냅샷 오버레이용 list."""
        cubes, labels = {}, {}
        for m in msg.markers:
            if m.action != 0:   # ADD 만
                continue
            if m.ns == 'tasks':
                cubes[m.id] = {'id': m.id,
                               'x': m.pose.position.x, 'y': m.pose.position.y,
                               'color': (m.color.r, m.color.g, m.color.b)}
            elif m.ns == 'task_labels':
                labels[m.id] = m.text
        tasks = []
        for tid, c in sorted(cubes.items()):
            c['label'] = labels.get(tid, f'task{tid}')
            tasks.append(c)
        self.tasks = tasks

    def _update_full_merge_view(self, participants: list):
        """2대 이상 통신 범위 만남 시 호출. participants 안 robot 만 합성해
        비참여 robot 의 stale merged_map 이 섞이지 않도록 한다.
        각 robot 의 merged_map 을 한 번 더 합성해 last_full_merge_* 갱신.
        통신 단절 framing 하의 "robot 들이 종합으로 알 수 있었던 정보" 의 시각화."""
        valid = [i for i in participants
                 if self.robot_merged_maps[i] is not None
                 and self.robot_merged_infos[i] is not None]
        if len(valid) < 2:
            return

        best_idx = valid[0]
        best_size = self.robot_merged_infos[best_idx].height * self.robot_merged_infos[best_idx].width
        for i in valid[1:]:
            sz = self.robot_merged_infos[i].height * self.robot_merged_infos[i].width
            if sz > best_size:
                best_size = sz
                best_idx = i

        ref_obj = self.robot_merged_infos[best_idx]
        ref_info = {
            'height': ref_obj.height, 'width': ref_obj.width,
            'resolution': ref_obj.resolution,
            'origin_x': ref_obj.origin.position.x,
            'origin_y': ref_obj.origin.position.y,
        }
        merged_dicts = []
        for i in valid:
            info_obj = self.robot_merged_infos[i]
            merged_dicts.append({
                'data': self.robot_merged_maps[i],
                'info': {
                    'height': info_obj.height, 'width': info_obj.width,
                    'resolution': info_obj.resolution,
                    'origin_x': info_obj.origin.position.x,
                    'origin_y': info_obj.origin.position.y,
                }
            })

        self.last_full_merge_map = self.merger.merge(merged_dicts, ref_info)
        self.last_full_merge_info = ref_info
        self.get_logger().info(
            f'{len(valid)}-robot 만남 감지 → full-merge view 갱신 ({ref_info["width"]}x{ref_info["height"]})')

    def _init_clock_check(self):
        # 첫 유효 sim_time 으로 exp_start_ns 고정. 한 번 성공하면 timer cancel.
        if self._exp_start_ns is not None:
            return
        now_ns = self.get_clock().now().nanoseconds
        if now_ns == 0:
            return  # /clock 아직 미수신
        self._exp_start_ns = now_ns
        self.get_logger().info(
            f'[COVERAGE] exp_start_ns={now_ns} (sim_time 기준). '
            f'이후 모든 elapsed 는 이 시점 기준 sim_seconds')
        self._clock_init_timer.cancel()

    def _info_tuple(self, info):
        # dict / MapMetaData 양쪽 입력을 (res, ox, oy) 로 통일.
        if isinstance(info, dict):
            return info['resolution'], info['origin_x'], info['origin_y']
        return (info.resolution,
                info.origin.position.x, info.origin.position.y)

    def _record_coverage(self):
        if self._world_map is None or self._total_free is None:
            return

        gt_res = self._world_info.resolution
        gt_ox = self._world_info.origin.position.x
        gt_oy = self._world_info.origin.position.y
        gh, gw = self._world_map.shape

        # 세 로봇의 raw shared_map (GT 보정 origin) 을 GT grid 에 스탬프 → union.
        explored_in_gt = np.zeros((gh, gw), dtype=bool)
        any_map = False

        for i in range(NUM_ROBOTS):
            m = self.robot_shared_maps[i]
            info = self.robot_shared_infos[i]
            if m is None or info is None:
                continue
            m_res, m_ox, m_oy = self._info_tuple(info)

            if abs(m_res - gt_res) > 1e-6:
                if not self._res_mismatch_warned:
                    self.get_logger().warn(
                        f'[COVERAGE] resolution 불일치: robot{i}={m_res} vs gt={gt_res}')
                    self._res_mismatch_warned = True
                continue

            if not self._origin_check_logged[i]:
                self.get_logger().info(
                    f'[COVERAGE] robot{i} shared_map origin=({m_ox:.2f},{m_oy:.2f}) '
                    f'size={m.shape[1]}x{m.shape[0]} — GT 정렬 가정 확인')
                self._origin_check_logged[i] = True

            # origin 차이를 정수 grid offset 으로 → 슬라이스 정렬.
            col_diff = (m_ox - gt_ox) / gt_res
            row_diff = (m_oy - gt_oy) / gt_res
            col_off = int(round(col_diff))
            row_off = int(round(row_diff))
            col_res = abs(col_diff - col_off)
            row_res = abs(row_diff - row_off)
            # sub-cell residual ≥ 0.25 → 한 셀 어긋남 가능. robot 별 1회 경고.
            if (col_res > 0.25 or row_res > 0.25) and not getattr(
                    self, f'_residual_warned_{i}', False):
                self.get_logger().warn(
                    f'[COVERAGE] robot{i} sub-cell residual '
                    f'col={col_res:.3f} row={row_res:.3f} (≥0.25 → 한 셀 어긋남 가능)')
                setattr(self, f'_residual_warned_{i}', True)
            mh, mw = m.shape
            r0 = max(0, row_off); c0 = max(0, col_off)
            r1 = min(gh, row_off + mh); c1 = min(gw, col_off + mw)
            if r1 <= r0 or c1 <= c0:
                continue
            mr0, mc0 = r0 - row_off, c0 - col_off
            mr1, mc1 = mr0 + (r1 - r0), mc0 + (c1 - c0)
            m_slice = m[mr0:mr1, mc0:mc1]
            explored_in_gt[r0:r1, c0:c1] |= (m_slice >= 0) & (m_slice <= 50)
            any_map = True

        if not any_map:
            return

        gt_free = (self._world_map == 0)
        explored_free = gt_free & explored_in_gt
        pct = float(explored_free.sum()) / self._total_free * 100.0

        if self._exp_start_ns is None:
            return  # clock 미수신 tick 은 skip
        now_ns = self.get_clock().now().nanoseconds
        elapsed = (now_ns - self._exp_start_ns) * 1e-9
        self._coverage_log.append((elapsed, pct))
        self.coverage_pub.publish(Float32(data=float(pct)))   # VLM 입력용 발행

        if pct >= COVERAGE_DONE_PCT and not self._coverage_95_logged:
            self.get_logger().info(f'[COVERAGE] {COVERAGE_DONE_PCT:.0f}% 도달: {elapsed:.1f}s')
            self._coverage_95_logged = True

        self._check_exploration_done(pct, elapsed)

        self._save_coverage_csv()

    def _save_coverage_csv(self):
        path = os.path.join(self.save_dir, 'coverage.csv')
        with open(path, 'w') as f:
            f.write('elapsed_sec,coverage_pct\n')
            for elapsed, pct in self._coverage_log:
                f.write(f'{elapsed:.1f},{pct:.2f}\n')

    def _request_shutdown(self):
        """탐사 종료 후 SHUTDOWN_DELAY 경과 → main 루프가 spin 종료 → launch shutdown."""
        self.get_logger().info(f'[SHUTDOWN] 탐사 종료 {SHUTDOWN_DELAY:.0f}s 경과 → launch 종료')
        self._shutdown_requested = True

    def _check_exploration_done(self, pct, elapsed):
        """종료 트리거: coverage≥95% AND 전 task done/failed(노랑·회색 0개) → 1회 발행.

        discovered(노랑·수행대기) 또는 undiscovered(회색·미발견) 가 하나라도 있으면
        종료하지 않는다. task 마커 미수신(self.tasks 빈 list) 이면 평가 보류.
        """
        if self._exploration_done_sent or pct < COVERAGE_DONE_PCT or not self.tasks:
            return
        states = [_task_color_state(t['color']) for t in self.tasks]
        if any(s in ('discovered', 'undiscovered') for s in states):
            return
        self._exploration_done_sent = True
        self.done_pub.publish(Bool(data=True))
        self.create_timer(SHUTDOWN_DELAY, self._request_shutdown)  # 정리 시간 후 launch 종료
        done = sum(s == 'done' for s in states)
        failed = sum(s == 'failed' for s in states)
        self.get_logger().info(
            f'[EXPLORATION DONE] coverage={pct:.1f}% (>= {COVERAGE_DONE_PCT}), '
            f'task done={done} failed={failed} / total={len(states)} @ {elapsed:.1f}s '
            f'→ /exploration_done 발행 (로봇 정지)')
        try:
            with open(os.path.join(self.save_dir, 'exploration_done.txt'), 'w') as f:
                f.write(f'elapsed_sec={elapsed:.1f}\ncoverage_pct={pct:.2f}\n'
                        f'task_done={done}\ntask_failed={failed}\ntask_total={len(states)}\n')
        except Exception as exc:
            self.get_logger().warn(f'exploration_done.txt 저장 실패: {exc}')

    def _save_snapshot(self):
        if not any(m is not None for m in self.robot_merged_maps):
            if not any(m is not None for m in self.local_maps):
                self.get_logger().warn('맵 없음 — 대기')
                return

        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        ms = datetime.now().microsecond // 1000
        filepath = f'{self.save_dir}/snapshot_{ts}_{ms:04d}.png'

        robot_map_dicts = []
        for i in range(NUM_ROBOTS):
            mdata = self.robot_merged_maps[i]
            minfo = self.robot_merged_infos[i]
            if mdata is None:
                mdata = self.local_maps[i]
                minfo = self.local_infos[i]
            if mdata is not None and minfo is not None:
                robot_map_dicts.append({
                    'data': mdata,
                    'resolution': minfo.resolution,
                    'origin_x': minfo.origin.position.x,
                    'origin_y': minfo.origin.position.y,
                })
            else:
                robot_map_dicts.append(None)

        if self.last_full_merge_map is not None:
            global_map = self.last_full_merge_map
            global_res = self.last_full_merge_info['resolution']
            global_ox = self.last_full_merge_info['origin_x']
            global_oy = self.last_full_merge_info['origin_y']
        else:
            global_map, global_res, global_ox, global_oy = None, 0.05, 0.0, 0.0

        self.renderer.render_decentralized(
            filepath=filepath,
            robot_maps=robot_map_dicts,
            global_map=global_map,
            global_res=global_res,
            global_ox=global_ox,
            global_oy=global_oy,
            path_accum=self.path_accum,
            astar_paths=self.astar_paths,
            robot_positions=self.robot_pos,
            cluster_centers=self.cluster_centers,
            robot_frontiers=self.robot_frontiers,
            rv_point=self.rv_point,
            centers_by_robot=self.centers_by_robot,
            tasks=self.tasks,
        )
        self.get_logger().info(f'저장: {filepath}')

def main(args=None):
    rclpy.init(args=args)
    node = VisualizerNode()
    try:
        while rclpy.ok() and not node._shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
