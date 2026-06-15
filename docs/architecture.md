# architecture.md — 노드·데이터 흐름·FSM

본 문서는 코드 사실만 기록한다. 연구 의도·RQ 는 `research-plan.md`,
토픽 라인 번호와 메시지 타입은 `api-reference.md`, 모듈 입출력 계약은
`module-contracts.md` 를 참조.

## 1. 한눈에 보는 그림 (Decentralized, 기본 모드)

```
            ┌────────────────────┐
            │ virtual_simulator  │  /clock, /{ns}/scan, /{ns}/odom, TF
            │ (또는 Gazebo)       │
            └─────────┬──────────┘
                      ▼
      ┌────────────────────────────────────────────────────────────┐
      │  slam_toolbox × 3   →   /{ns}/map  (각 로봇의 local map)     │
      └─────────┬──────────────────┬──────────────────┬─────────────┘
                ▼                  ▼                  ▼
       ┌──────────────┐  ┌──────────────┐  ┌──────────────┐
       │ robot_agent_ │  │ robot_agent_ │  │ robot_agent_ │
       │ node tb3_0   │  │ node tb3_1   │  │ node tb3_2   │
       │ (FSM·planner │  │              │  │              │
       │  ·MapMerger) │  │              │  │              │
       └───┬──────┬───┘  └───┬──────┬───┘  └───┬──────┬───┘
           │      │          │      │          │      │
   shared_map  /{ns}/   shared_map  …           …
   ↔ peers     merged_map (관측 union, TRANSIENT_LOCAL)
           │      │          │      │          │      │
           ▼      ▼          ▼      ▼          ▼      ▼
       ┌─────────────────────────────────────────────────┐
       │  Nav2 stack × 3  (controller / planner / BT /   │
       │  smoother / behavior / waypoint / velocity)     │
       │  ← /{ns}/navigate_to_pose (action)               │
       └─────────────────────────────────────────────────┘

   ┌──────────────────┐                ┌──────────────────┐
   │ coordinator_node │ /rendezvous_command │ visualizer_node │
   │ (랑데부 타이밍만) │ ───────▶ all bots │ (4-panel PNG 저장)│
   └──────────────────┘                └──────────────────┘
```

3 로봇 모두가 자기 `merged_map`·자기 FSM·자기 `ExplorationPlanner` 인스턴스를 들고 있다.
글로벌 단일 권위자는 없으며, K-means 영역 분할은 **통신 범위 안에서 leader (= min robot_id)
역할로 1회씩** 실행된다.

## 2. 두 모드 비교

| 항목 | Decentralized (기본) | Centralized (legacy) |
|---|---|---|
| Launch | `multi_explore_decentralized.launch.py`, `gazebo_decentralized.launch.py` | `multi_explore.launch.py` |
| 탐색 메인 노드 | `robot_agent_node × 3` (`nodes/robot_agent_node.py`) | `explorer_node × 1` (`nodes/explorer_node.py`) |
| 맵 합성 | 로봇별 자체 `MapMerger` (관측 union) | 외부 `map_merger_node` 1개 (`/{ns}/map → /map`) |
| K-means 트리거 | 통신 범위 진입 시 leader 가 `merged_map` 기준 1회 | `/merge_event` 수신 시 explorer_node 가 `/map` 기준 |
| 통신 모델 | 거리 ≤ `COMM_RANGE = 3.0 m` 에서만 `shared_map` 콜백 (`nodes/robot_agent_node.py:175`) | 단일 global map 가정 |
| 랑데부 명령 | `coordinator_node` 가 60 초 주기로 publish | `coordinator_node` + `map_merger_node` proximity 트리거 |
| 본 연구 사용 | **본 연구는 이 모드를 baseline 으로 사용** | 보조용 (legacy) |

이하 §3-§6 은 decentralized 기준. centralized 는 §4 에 간략 기록.

## 3. Decentralized 데이터 흐름 시퀀스

```
1. slam_toolbox(tb3_i) -- publish --> /tb3_i/map  (raw local)
2. robot_agent_node(tb3_i)._local_map_cb()
     - self.local_map ← msg
     - 첫 수신이면 merged_map = local_map.copy()
3. (주기 5s) robot_agent_node._publish_shared_map()
     -- publish --> /tb3_i/shared_map  (자기 local 그대로)
4. robot_agent_node(tb3_j)._received_shared_map_cb(msg, sender_id=i)
     - sender_id ∉ in_comm_robots 면 return  (← 통신 단절 시뮬)
     - SPAWN_POSES offset 으로 origin 보정 → received_maps[i] = {data, info}
     - last_merge_time 쿨다운(MERGE_COOLDOWN=15s) 통과 시
       participants 중 min_id == self.robot_id 이면 _run_kmeans_and_assign()
5. _do_merge() (주기 MERGE_PERIOD=2s)
     - perception.map_merger.MapMerger.merge([local, *received_maps], ref_info)
     - merged_map / merged_info 업데이트
     -- publish --> /tb3_i/merged_map (TRANSIENT_LOCAL QoS)
6. _run_kmeans_and_assign(participants):
     - ExplorationPlanner(num_robots=len(participants)).kmeans_partition(merged_map, ...)
     - auction 으로 클러스터↔로봇 매칭 (_auction_assign)
     - zones_by_robot JSON 으로 직렬화
     -- publish --> /kmeans_assignment  (글로벌)
     -- publish --> /tb3_i/cluster_info  (visualizer 용 동일 payload)
7. 비-leader 로봇 _kmeans_assignment_cb():
     - leader ∈ in_comm_robots 확인 후
     - self.zone_cells = set(zones[my_id])
     - self.planner.cluster_centers[robot_id] = centers[my_idx]
8. _plan() (주기 PLAN_PERIOD=3s, state==EXPLORE 만)
     - FrontierDetector.detect(local_map)
     - 시야 마진·blacklist (TTL 30s)·visited 필터
     - ExplorationPlanner.assign_targets(world_f, [self_dict], merged_map_info)
       ← 식 (6) 적용: F_kp = ||f - x|| + Δ·||f - c_k||  (zone 밖)
     - astar(grid, start, goal) 로 경로 검증
     - Nav2 NavigateToPose action 송신
9. nav2 → 도착·실패 결과 → _result_cb()
     - 도착 시 visited 에 추가
     - 실패 시 failed_goals[key] = now + BLACKLIST_TTL
```

식 (6) 의 zone-out penalty `Δ = 8.0` 은 `core/exploration_planner.py:21`,
zone 검사는 `:179` (`c_k = self.cluster_centers[robot_id]`), `VISITED_RADIUS = 0.8` 검사는
`:187`, 중복 할당 방지 `assigned_keys` 는 `:169`.

## 4. Centralized 데이터 흐름 (legacy)

```
slam_toolbox × 3  →  /tb3_i/map
                       │
                       ▼
              map_merger_node
                - perception.MapMerger.merge
                -- publish --> /map (TRANSIENT_LOCAL)
                - RendezvousManager.check_proximity / check_period
                -- publish --> /merge_event, /rendezvous_command
                       │
                       ▼
              explorer_node (단일 권위자)
                - /map subscribe (TRANSIENT_LOCAL QoS)
                - /merge_event 수신 시 K-means 재할당
                - RobotHandle × 3 가 각자 Nav2 client 보유
                - core/exploration_planner.ExplorationPlanner.assign_targets()
                  로 한 번에 3 로봇 goal 계산
                -- publish --> Nav2 NavigateToPose × 3
```

본 연구는 centralized 모드를 baseline 으로 쓰지 않는다 (decentralized 가
"통신 단절 + 랑데부" 시나리오를 그대로 시뮬레이션하기 때문). 자세한 이유는
`research-plan.md §2`.

## 5. FSM (per-robot, decentralized)

```
        ┌────────────┐  start (RobotAgentNode.__init__)
        │ INIT_SCAN  │  self.state ← 'INIT_SCAN' (line 67)
        └─────┬──────┘
              │ elapsed > 8.0s  (line 400)
              ▼
        ┌────────────┐
        │  EXPLORE   │ ◀──────────────┐
        └──┬──────┬──┘                │
           │      │                   │ timeout
           │      │                   │ rv_elapsed > RENDEZVOUS_TIMEOUT (30s, line 408)
           │      │                   │
           │      │  /rendezvous_command (Bool=true)
           │      │  → _rv_command_cb (line 199)
           │      ▼
           │   ┌─────────────┐
           │   │ RENDEZVOUS  │
           │   └─────────────┘
           │
           │  (coverage 95%, 외부 종료 신호 — 현재 코드는 명시적 DONE 전이 없음)
           ▼
        ┌────────────┐
        │   DONE     │   (RobotFSM.STATES 에는 존재, robot_agent_node 는 사용 X)
        └────────────┘
```

`RobotFSM` (`core/robot_state_machine.py`) 는 5 상태
(`INIT_SCAN / INIT_MERGE / EXPLORE / RENDEZVOUS / DONE`) 를 정의하지만, decentralized 의
`robot_agent_node` 는 `INIT_SCAN → EXPLORE ⇄ RENDEZVOUS` 3 상태만 사용한다
(`nodes/robot_agent_node.py:397-410`). `INIT_MERGE` 와 `DONE` 은 centralized 용 잔재.

## 6. TF 트리

```
              map
              │
   ┌──────────┼──────────┐
   │          │          │
tb3_0/odom  tb3_1/odom  tb3_2/odom
   │          │          │
tb3_0/      tb3_1/      tb3_2/
base_       base_       base_
footprint   footprint   footprint
   │          │          │
tb3_0/      …           …
base_link
   │
tb3_0/...   (LiDAR, wheel 등 URDF)
```

- `map → {ns}/odom` 은 `slam_toolbox` 가 publish (각 slam 인스턴스가 같은 `map` frame 사용).
- `{ns}/odom → {ns}/base_footprint` 은 robot_state_publisher / simulator 가 publish.
- `nav2_*.yaml` 의 모든 노드는 `remappings=[('tf', '/tf'), ('tf_static', '/tf_static')]`
  으로 절대경로 `/tf` 에 묶인다.
- 로봇 간 위치 조회는 모든 노드가 `tf_buffer.lookup_transform('map', f'{ns}/base_footprint', ...)`
  로 통일 (e.g. `nodes/robot_agent_node.py:311`).

## 7. 모듈 책임 분리 (코드 분류)

`setup.py:34-46` 의 7 개 entry_points 가 ROS 진입점. 나머지는 라이브러리.

| 디렉토리 | 의도 | ROS 의존 | 대표 파일 |
|---|---|---|---|
| `multi_explorer/nodes/` | ROS2 노드 (`rclpy.node.Node` 상속) | 있음 | `robot_agent_node.py`, `explorer_node.py`, `map_merger_node.py`, `coordinator_node.py`, `visualizer_node.py`, `task_manager_node.py` |
| `multi_explorer/core/` | 알고리즘 + FSM (순수 Python) | 없음 | `exploration_planner.py`, `rendezvous_manager.py`, `robot_state_machine.py`, `task_allocator.py`, `conflict_resolver.py` |
| `multi_explorer/perception/` | 맵·frontier 처리 | 없음 | `frontier_detector.py`, `map_merger.py`, `occupancy_map.py`, `map_visualizer.py` |
| `multi_explorer/planning/` | 경로/스코어링 | 없음 | `astar_planner.py`, `goal_selector.py`, `path_utils.py` |
| `multi_explorer/simulation/` | Gazebo 대체 + 시나리오 로더 | `virtual_simulator.py` 는 노드 일체형 | `virtual_simulator.py`, `scenario_loader.py` |
| `multi_explorer/utils/` | 격자·라인 유틸 | 없음 | `grid_utils.py`, `bresenham.py` |

ROS 노드는 **얇은 콜백**이고 알고리즘은 `core/` · `perception/` · `planning/` 의 순수 클래스가
들고 있다. `robot_agent_node` 는 예외로 두께가 크지만 (FSM·MapMerger·planner·blacklist 를
한 노드에서 운용), 그 안의 모든 호출은 위 라이브러리들의 객체 메서드.

## 8. TaskAllocator 위치와 현재 fallback

연구 산출물인 `core/task_allocator.py` 는 현재 **스켈레톤**이다.

```python
# core/task_allocator.py:11-33
class TaskAllocator:
    def __init__(self, num_robots=3): ...
    def add_task(self, task_pos, priority=1.0): ...
    def allocate(self, robot_positions) -> dict:
        # TODO: 오픈소스 TaskAllocation_DS.m 기반 구현
        return {}
```

이를 호출하도록 등록된 `nodes/task_manager_node.py:17-21` 은 logger 만 띄우는 스켈레톤이며,
**어느 launch 파일에서도 실행하지 않는다**. 따라서 현재 동작 중인 할당 경로는 다음 한 줄
fallback 이다.

```python
# nodes/robot_agent_node.py:472 (요약)
assignments = self.planner.assign_targets(world_f_filtered, [robot_dict], map_info_dict)
```

`ExplorationPlanner.assign_targets()` 는 IROS 2022 식 (6) 의 frontier 할당
(`core/exploration_planner.py:139`). 즉 `(좌표, duration)` 자리의 task = "다음에 갈 frontier
좌표 한 개" 로 환원된 상태이다.

> 현재 fallback (`assign_targets()`) 은 frontier 할당이며, 본 연구가 다루는 semantic
> task 할당 (화재·부상자 등) 과 구분된다. 자세한 disambiguate 는 `research-plan.md §2`.

향후 VLM 모듈의 입력·출력·fallback 계약은 `module-contracts.md §9` 에 명시한다. 평가
실험 구성은 `research-plan.md §5-§6`.
