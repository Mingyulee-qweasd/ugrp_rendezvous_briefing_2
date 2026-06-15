# api-reference.md — 토픽·노드·상수 표

코드 사실만 기록. ROS 2 Humble + `rmw_cyclonedds_cpp`. 모든 토픽은 grep 으로 검증
완료했다 (`grep -n "create_publisher\|create_subscription"`). 라인 번호 변경 시
본 문서를 다시 동기화하라.

## 1. 노드 (entry_points)

`ros2_ws/src/multi_explorer/setup.py:34-46` 에 등록된 7 개 console script.

| executable | 클래스 | 진입 파일 | 인스턴스 수 (decentralized) | 역할 한 줄 |
|---|---|---|---|---|
| `robot_agent_node` | `RobotAgentNode` | `nodes/robot_agent_node.py` | 3 (per `tb3_i`) | per-robot FSM·MapMerger·planner·Nav2 client |
| `explorer_node` | `ExplorerNode` | `nodes/explorer_node.py` | 0 — centralized 전용 | 단일 권위자 frontier 할당 + Nav2 (legacy) |
| `coordinator_node` | `CoordinatorNode` | `nodes/coordinator_node.py` | 1 | 랑데부 타이밍 publish (60 초 주기), INIT_SCAN 회전 |
| `map_merger_node` | `MapMergerNode` | `nodes/map_merger_node.py` | 0 — centralized 전용 | `/{ns}/map` 들을 `/map` 으로 합성 + proximity 트리거 |
| `visualizer_node` | `VisualizerNode` | `nodes/visualizer_node.py` | 1 | 4-panel PNG 스냅샷 저장 (10 초 주기) |
| `task_manager_node` | `TaskManagerNode` | `nodes/task_manager_node.py` | **0 — STUB, 어느 launch 도 미실행** | `TaskAllocator` 호출 자리 (현재 logger only) |
| `virtual_simulator` | `VirtualSimulator` | `simulation/virtual_simulator.py` | 1 (Gazebo 미사용 시) | LiDAR·odom·TF·`/clock` publish |

## 2. Per-namespace 토픽 (각 `tb3_i` 마다 하나씩 — 표는 `{ns}` 표기)

### 2.1 `robot_agent_node` (decentralized 메인)

| 토픽 | 방향 | 타입 | QoS | 파일:라인 |
|---|---|---|---|---|
| `/{ns}/map` | sub | `nav_msgs/OccupancyGrid` | depth=10 | `nodes/robot_agent_node.py:108` |
| `/{ns}/shared_map` | sub (다른 로봇들 것) | `nav_msgs/OccupancyGrid` | depth=10 | `nodes/robot_agent_node.py:116` |
| `/{ns}/shared_map` | pub (자기 로컬을 전달용으로) | `nav_msgs/OccupancyGrid` | depth=10 | `nodes/robot_agent_node.py:127` |
| `/{ns}/merged_map` | pub | `nav_msgs/OccupancyGrid` | depth=1, TRANSIENT_LOCAL, RELIABLE | `nodes/robot_agent_node.py:136` |
| `/{ns}/agent_state` | pub | `std_msgs/String` | depth=10 | `nodes/robot_agent_node.py:139` |
| `/{ns}/cluster_info` | pub | `std_msgs/String` (JSON) | depth=10 | `nodes/robot_agent_node.py:140` |
| `/visited_path/{ns}` | pub | `nav_msgs/Path` | depth=10 | `nodes/robot_agent_node.py:141` |
| `/{ns}/frontiers` | pub | `visualization_msgs/MarkerArray` | depth=10 | `nodes/robot_agent_node.py:142` |
| `/{ns}/astar_path` | pub | `nav_msgs/Path` | depth=10 | `nodes/robot_agent_node.py:143` |

### 2.2 `explorer_node` (centralized 메인, legacy)

| 토픽 | 방향 | 타입 | QoS | 파일:라인 |
|---|---|---|---|---|
| `/map` | sub | `nav_msgs/OccupancyGrid` | depth=1, TRANSIENT_LOCAL, RELIABLE | `nodes/explorer_node.py:182` |
| `/system_state` | sub | `std_msgs/String` | depth=10 | `nodes/explorer_node.py:186` |
| `/merge_event` | sub | `std_msgs/Bool` | depth=10 | `nodes/explorer_node.py:190` |
| `/exploration_done` | pub | `std_msgs/Bool` | depth=10 | `nodes/explorer_node.py:194` |
| `/exploration_markers` | pub | `visualization_msgs/MarkerArray` | depth=10 | `nodes/explorer_node.py:195` |
| `/astar_paths` | pub | `visualization_msgs/MarkerArray` | depth=10 | `nodes/explorer_node.py:197` |
| `/cluster_info` | pub | `std_msgs/String` (JSON) | depth=10 | `nodes/explorer_node.py:198` |
| `/visited_path/{ns}` | pub (×3) | `nav_msgs/Path` | depth=10 | `nodes/explorer_node.py:201` |

### 2.3 `map_merger_node` (centralized 모드)

| 토픽 | 방향 | 타입 | QoS | 파일:라인 |
|---|---|---|---|---|
| `/{ns}/map` (× 3) | sub | `nav_msgs/OccupancyGrid` | depth=10 | `nodes/map_merger_node.py:48` |
| `/map` | pub | `nav_msgs/OccupancyGrid` | depth=1, TRANSIENT_LOCAL, RELIABLE | `nodes/map_merger_node.py:58` |
| `/merge_event` | pub | `std_msgs/Bool` | depth=10 | `nodes/map_merger_node.py:61` |
| `/rendezvous_command` | pub | `std_msgs/Bool` | depth=10 | `nodes/map_merger_node.py:62` |

### 2.4 `visualizer_node`

| 토픽 | 방향 | 타입 | QoS | 파일:라인 |
|---|---|---|---|---|
| `/{ns}/merged_map` (× 3) | sub | `nav_msgs/OccupancyGrid` | TRANSIENT_LOCAL, RELIABLE | `nodes/visualizer_node.py:52` |
| `/{ns}/map` (× 3) | sub | `nav_msgs/OccupancyGrid` | depth=10 | `nodes/visualizer_node.py:55` |
| `/{ns}/frontiers` (× 3) | sub | `visualization_msgs/MarkerArray` | depth=10 | `nodes/visualizer_node.py:58` |
| `/{ns}/astar_path` (× 3) | sub | `nav_msgs/Path` | depth=10 | `nodes/visualizer_node.py:61` |
| `/visited_path/{ns}` (× 3) | sub | `nav_msgs/Path` | depth=10 | `nodes/visualizer_node.py:64` |
| `/{ns}/cluster_info` (× 3) | sub | `std_msgs/String` (JSON) | depth=10 | `nodes/visualizer_node.py:67` |

### 2.5 `virtual_simulator`

| 토픽 | 방향 | 타입 | QoS | 파일:라인 |
|---|---|---|---|---|
| `/clock` | pub | `rosgraph_msgs/Clock` | depth=10 | `simulation/virtual_simulator.py:52` |
| `/{ns}/scan` (× 3) | pub | `sensor_msgs/LaserScan` | depth=10 | `simulation/virtual_simulator.py:53` |
| `/{ns}/odom` (× 3) | pub | `nav_msgs/Odometry` | depth=10 | `simulation/virtual_simulator.py:55` |
| `/robot_markers` | pub | `visualization_msgs/MarkerArray` | depth=10 | `simulation/virtual_simulator.py:57` |
| `/{ns}/cmd_vel` (× 3) | sub | `geometry_msgs/Twist` | depth=10 | `simulation/virtual_simulator.py:60` |
| TF (`map → {ns}/odom → {ns}/base_footprint`) | broadcast | `tf2_msgs/TFMessage` | — | `simulation/virtual_simulator.py:49, 171` |

## 3. Global 토픽 (네임스페이스 없음)

| 토픽 | 방향 (출처 → 수신처) | 타입 | 의미 | 출처 라인 |
|---|---|---|---|---|
| `/rendezvous_command` | `coordinator_node` (또는 centralized 의 `map_merger_node`) → 모든 `robot_agent_node` | `std_msgs/Bool` | `True` 수신 시 `RENDEZVOUS` 진입 | `nodes/coordinator_node.py:31` / `nodes/map_merger_node.py:62` |
| `/kmeans_assignment` | leader `robot_agent_node` → 다른 `robot_agent_node` | `std_msgs/String` (JSON, §7 참고) | K-means 결과 (centers + zones) 전파 | `nodes/robot_agent_node.py:129` (pub), `:123` (sub) |
| `/cluster_info` | `explorer_node` (centralized) | `std_msgs/String` (JSON) | visualizer 용 (centralized 경로) | `nodes/explorer_node.py:198` |
| `/merge_event` | `map_merger_node` → `explorer_node` | `std_msgs/Bool` | centralized 에서 K-means 재할당 트리거 | `nodes/map_merger_node.py:61` |
| `/system_state` | (외부, 현재 미발행) → `explorer_node` | `std_msgs/String` | system-level FSM 신호 (legacy hook) | `nodes/explorer_node.py:186` |
| `/exploration_done` | `explorer_node` | `std_msgs/Bool` | 종료 신호 (centralized) | `nodes/explorer_node.py:194` |
| `/{ns}/cmd_vel` | `coordinator_node` (INIT_SCAN 회전용) | `geometry_msgs/Twist` | INIT_SCAN 8 초 동안 angular.z=0.5 | `nodes/coordinator_node.py:28, 41-48` |

`/kmeans_assignment` 의 sub 측은 `nodes/robot_agent_node.py:123` (`_kmeans_assignment_cb`).
leader-only 무시 로직은 `:207-208`.

## 4. Nav2 / SLAM 외부 인터페이스

| 인터페이스 | 종류 | 방향 | 출처 |
|---|---|---|---|
| `/{ns}/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | client (robot_agent_node, explorer_node) ↔ server (`bt_navigator`) | `nodes/robot_agent_node.py:146`, `nodes/explorer_node.py:58` |
| `/{ns}/map` | `nav_msgs/OccupancyGrid` (pub) | `slam_toolbox` → 본 패키지 노드들 | `config/slam_*.yaml` 의 `map_name: /{ns}/map` |
| `/{ns}/map_metadata` | `nav_msgs/MapMetaData` | `slam_toolbox` | `config/slam_*.yaml` remap |
| `tf` / `tf_static` | `tf2_msgs/TFMessage` | `slam_toolbox`, `nav2_*`, `robot_state_publisher` | `nav2_*.yaml` remap `('tf', '/tf'), ('tf_static', '/tf_static')` |

Nav2 controller·planner·BT·smoother·behavior·waypoint·velocity 7-노드 lifecycle 은
`launch/multi_explore_decentralized.launch.py` 의 `nav2_nodes(ns)` 함수가 한 번에
띄운다 (각 ns 마다 `lifecycle_manager_navigation` 으로 묶음).

## 5. Action / Service

- **커스텀 `.action` / `.srv` / `.msg` 정의 없음.** `package.xml` 에 message-generation
  의존성도 없다. 본 패키지가 사용하는 action 은 `nav2_msgs/action/NavigateToPose` 한
  가지뿐.
- 향후 semantic task 입력 메시지가 필요하면 새 msg 패키지를 별도로 만들 것
  (`module-contracts.md §9` 의 `ω_j` 스키마 참조).

## 6. 주요 상수표

### 6.1 통신·랑데부·할당 (`nodes/robot_agent_node.py:38-43`)

| 상수 | 값 | 의미 | 변경 영향 |
|---|---|---|---|
| `COMM_RANGE` | `3.0 m` | 두 로봇 간 거리 임계값. 이 안에서만 `/{ns}/shared_map` 콜백이 동작 | 통신 단절 시뮬 강도 |
| `MERGE_COOLDOWN` | `15.0 s` | 한 번 K-means 재할당 후 다음 트리거까지 최소 간격 | leader 의 K-means 진동 |
| `PLAN_PERIOD` | `3.0 s` | `_plan()` (frontier 탐색) 주기 | Nav2 goal 갱신 빈도 |
| `BLACKLIST_TTL` | `30.0 s` | 실패한 goal 의 자동 해제 시간 | "데드락 → 재시도" 사이클 |
| `RENDEZVOUS_TIMEOUT` | `30.0 s` | 랑데부 명령 후 EXPLORE 복귀까지 최대 대기 | 랑데부 실패 허용도 |
| `MERGE_PERIOD` | `2.0 s` | `_do_merge()` (자체 맵 합성) 주기 | `merged_map` freshness |

### 6.2 IROS 2022 식 (6) 파라미터 (`core/exploration_planner.py:21-22`)

| 상수 | 값 | 의미 |
|---|---|---|
| `DELTA` | `8.0` | zone-out penalty: `F_kp = ||f - x|| + Δ·||f - c_k||` (f ∉ ζ_k) |
| `VISITED_RADIUS` | `0.8 m` | 이미 방문 처리할 거리 임계값 (visited 와 frontier 거리) |

> `DELTA` / `VISITED_RADIUS` 를 변경하면 IROS 2022 weighted-sum baseline 측정이 무효화된다.
> Phase 1 baseline 재실험 필수.

### 6.3 Coordinator (`nodes/coordinator_node.py:13-16`)

| 상수 | 값 | 의미 |
|---|---|---|
| `NUM_ROBOTS` | `3` | 로봇 수 |
| `ROBOT_NS` | `['tb3_0', 'tb3_1', 'tb3_2']` | 네임스페이스 |
| `RENDEZVOUS_PERIOD` | `60.0 s` | 강제 랑데부 명령 주기 |
| `INIT_SCAN_SEC` | `8.0 s` | INIT_SCAN 회전 시간 (`angular.z = 0.5`) |

### 6.4 Map Merger / Rendezvous (`nodes/map_merger_node.py`, `core/rendezvous_manager.py`)

| 상수 | 값 | 위치 |
|---|---|---|
| `RendezvousManager.merge_distance` | `3.0 m` (centralized) / `2.0` (default) | `nodes/map_merger_node.py:32`, `core/rendezvous_manager.py:30` |
| `rendezvous_period` | `60.0 s` | `nodes/map_merger_node.py:32` |
| `gamma` (랑데부 경로 risk) | `0.5` | `core/rendezvous_manager.py:31` |
| `MAP_PUBLISH_COOLDOWN` | `5.0 s` | `nodes/map_merger_node.py:98` |
| `MERGE_EVENT_COOLDOWN` | `10.0 s` | `nodes/map_merger_node.py:99` |

### 6.5 Frontier Detector (`perception/frontier_detector.py:16-18`)

| 상수 | 값 | 의미 |
|---|---|---|
| `SOBEL_THRESHOLD` | `20` | Sobel edge 임계값 |
| `OBSTACLE_INFLATE` | `5` (cells) | 벽 근처 frontier 제거 반경 |
| `MIN_CLUSTER_SIZE` | `3` | 노이즈 frontier 제거 |

### 6.6 SLAM / Virtual Sim 해상도 (혼동 주의)

| 컨텍스트 | 해상도 | 위치 |
|---|---|---|
| `slam_toolbox` raw `/{ns}/map` | `0.05 m` | `config/slam_tb3_{0,1,2}.yaml` (`resolution: 0.05`) |
| `virtual_simulator` 내부 격자 | `0.1 m` | `simulation/virtual_simulator.py:23` (`RESOLUTION = 0.1`) |

이 두 값은 같은 변수명을 쓰지만 좌표계가 다르다 (simulator 내부 collision 격자 vs
SLAM 출력 occupancy grid). 직접 변환 금지 — Nav2 costmap 은 SLAM raw 기반이며
simulator 격자는 LiDAR ray 캐스팅 collision 검사에만 쓰인다.

### 6.7 Spawn Pose (3 곳 동기화 필수)

| 로봇 | (x, y) | 위치 |
|---|---|---|
| `tb3_0` | `(-1.0, 0.0)` | `nodes/robot_agent_node.py:47`, `launch/gazebo_decentralized.launch.py` SPAWN_POSES, `config/map_merge_params.yaml` `/tb3_0/map_merge/init_pose_x` |
| `tb3_1` | `(1.0, 0.0)` | 같은 3 곳 |
| `tb3_2` | `(0.0, 1.5)` | 같은 3 곳 |

centralized + virtual sim 모드에선 `nodes/explorer_node.py:34` (`ROBOT_STARTS`) 와
`simulation/virtual_simulator.py:30` (`ROBOT_STARTS`) 가 따로 `(0.0, 0.0), (0.5, 0.0),
(0.25, 0.4)` 을 사용한다 — Gazebo 모드와 좌표계가 다름에 주의.

### 6.8 Nav2 (`config/nav2_tb3_*.yaml` + `launch/*.launch.py` 의 `dwb_params()`)

| 상수 | 값 | 위치 |
|---|---|---|
| `FollowPath.max_vel_x` | `0.26 m/s` | launch `dwb_params()` |
| `FollowPath.max_vel_theta` | `1.0 rad/s` | launch `dwb_params()` |
| `FollowPath.acc_lim_x` | `2.5 m/s²` | launch `dwb_params()` |
| `FollowPath.xy_goal_tolerance` | `0.25 m` | launch `dwb_params()` |
| local costmap `inflation_radius` | `0.55 m` | `config/nav2_tb3_0.yaml:89, 124` |
| controller_server `max_vel_x` | `0.26` | `config/nav2_tb3_0.yaml:24` |

DWB critic 목록: `RotateToGoal, Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist,
GoalDist` (launch 파일 상단 `DWB_CRITICS`).

### 6.9 환경 변수 (`docker/entrypoint.sh:18-19`, `docker-compose.yml:8-9`, `docker/Dockerfile:63-64`)

| 변수 | 값 |
|---|---|
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` |
| `TURTLEBOT3_MODEL` | `burger` |
| `LIBGL_ALWAYS_SOFTWARE` | `1` (Intel Arc iGPU 회피용) |
| `GALLIUM_DRIVER` | `llvmpipe` |

## 7. JSON 토픽 스키마

ROS 측 type 은 `std_msgs/String` 이지만 payload 는 JSON. publish 측의 직렬화 위치를
같이 적어둔다.

### 7.1 `/kmeans_assignment` (그리고 `/{ns}/cluster_info` 도 동일 payload)

`nodes/robot_agent_node.py:381-388` 에서 `json.dumps(...)` 로 인코딩.

```json
{
  "leader": 0,
  "participants": [0, 1, 2],
  "centers": [[1.23, -0.45], [2.10, 0.80], [-0.50, 1.20]],
  "sizes": [142, 178, 95],
  "zones": {
    "0": [[12, 34], [12, 35], ...],
    "1": [[40, 50], ...],
    "2": [[60, 12], ...]
  }
}
```

| 필드 | 타입 | 의미 |
|---|---|---|
| `leader` | int | K-means 를 실행한 로봇 id (= participants 중 min) |
| `participants` | list[int] | 통신 범위 안의 robot_id 목록 (오름차순) |
| `centers` | list[list[float, float]] | 각 클러스터 중심의 월드 좌표 `(x, y)` |
| `sizes` | list[int] | 클러스터별 셀 수 (zone 자르기 전 원본 크기) |
| `zones["i"]` | list[list[int, int]] | 로봇 `i` 에게 할당된 셀 `(row, col)` 리스트. 최대 2000 개로 잘려 publish |

수신 측 (`_kmeans_assignment_cb`, `nodes/robot_agent_node.py:203`) 은 다음을 검사한다.

1. `leader == self.robot_id` 면 자기 메시지이므로 무시 (`:207-208`)
2. `self.robot_id ∉ participants` 면 무시 (`:210-211`)
3. `leader ∉ self.in_comm_robots` 면 무시 (`:212-213`) — 통신 단절 시뮬 정합성
4. `centers[my_idx]` 를 `self.planner.cluster_centers[self.robot_id]` 에 반영
5. `zones[str(self.robot_id)]` 를 `self.zone_cells` 로 복원

### 7.2 `/cluster_info` (centralized, `nodes/explorer_node.py:198`)

centralized 경로의 동일 의도 JSON. visualizer 의 `_cluster_info_cb`
(`nodes/visualizer_node.py:103`) 는 `data['centers']` 만 읽어서 시각화한다.

```json
{ "centers": [[x, y], ...] }
```

centralized 모드에서 `explorer_node` 가 자체 K-means 결과를 publish 할 때 사용 (정확한
직렬화 호출부는 `nodes/explorer_node.py` 내 publish 시점에 동일 형태). decentralized
경로의 풍부한 payload (participants/sizes/zones 포함) 와 구분된다.

### 7.3 `/{ns}/agent_state`

`std_msgs/String`. payload 는 단일 상태명 문자열 (예: `"EXPLORE"`).
`nodes/robot_agent_node.py:403-405` 에서 INIT_SCAN → EXPLORE 전이 시 1 회 publish.
향후 이질 로봇 상태 (`battery, capability, max_speed`) 까지 담는 JSON 으로 확장 예정
— `module-contracts.md §9` 의 `s_i` 항목 참조.
