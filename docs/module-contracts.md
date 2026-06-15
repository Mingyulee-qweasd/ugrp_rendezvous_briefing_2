# Module Contracts — UGRP Multi-Robot Exploration

각 stack 모듈이 호출자에게 무엇을 **보장**하고, 어떤 입력 **가정**에 의존하며,
계약이 깨졌을 때 어떤 **증상**으로 드러나고, 어떻게 **빠르게 검증**할지 적는다.

본 문서의 범위는 두 영역으로 나뉜다.
1. **§2 - §8**: 이미 구현된 stack 모듈 — 계약은 코드 사실에서 역추적.
2. **§9**: 본 연구의 산출물인 `TaskAllocator` (현재 스텁) 가 향후 호출자에게 보장해야
   할 계약 — 본 연구 자체가 정의해야 하는 부분.

cross-doc: 토픽·메시지 시그니처는 `api-reference.md`. 모듈 책임 배치는
`architecture.md`. 식 근거는 `paper-notes.md`. semantic task 와 frontier 할당의
차이는 `research-plan.md §2`.

---

## §1. Contract 정의

본 문서에서 "contract" 는 다음 네 요소다.

- **보장 (Guarantees)**: 호출자가 출력에서 기대해도 되는 사실. 모듈이 책임진다.
- **가정 (Assumptions)**: 입력·환경에 대한 전제. 깨지면 보장도 깨진다.
- **깨지면 증상 (Failure modes)**: 가정이 위반되었을 때 외부에서 관찰 가능한 형태.
- **빠른 검증 (Quick check)**: 한 줄 명령으로 보장이 살아 있는지 확인하는 방법.

stack 모듈 (§2 - §8) 의 동작은 고정. 다만 출처는 셋으로 분리된다 —
**frontier·exploration·rendezvous 로직 (§4·§6·§7)** 은 IROS 2022 (식 (6)·(8)) 기반,
**SLAM (§2)·Nav2 (§3)** 는 표준 ROS2 패키지, **MapMerger (§5)·FSM (§8)** 은 custom 구현.
연구 산출물인 §9 의 계약은 본 연구가 새로 정의하므로 표현이 다르다 (입력·출력
타입·fallback 구조 까지 명시).

---

## §2. SLAM (`slam_toolbox`)

| 항목 | 내용 |
|---|---|
| 보장 | 로봇 `tb3_i` 네임스페이스에서 `/{ns}/map` 으로 `nav_msgs/OccupancyGrid` 를 주기 publish. `-1=unknown / 0..50=free / 51..100=occupied` 인코딩 유지. `map → odom` TF 발행 |
| 가정 | LiDAR `/{ns}/scan` 이 ≥10 Hz 로 들어오고, `odom → base_footprint` TF 가 연속적 |
| 깨지면 증상 | `/{ns}/map` 의 cell value 전부 -1 로 정체. TF 트리에서 `map` 노드 소실. RViz 에서 frontier marker 가 한 곳에 고정 |
| 빠른 검증 | `ros2 topic hz /tb3_0/map`, `ros2 run tf2_tools view_frames` |

SLAM 출력 인코딩은 stack 의 모든 후속 모듈이 의존한다. `MapMerger` (§5),
`FrontierDetector` (§4), `ExplorationPlanner` (§6) 모두 이 세 값 분류를 그대로 사용
하므로 SLAM 이 0/100 binary 만 채우면 frontier 검출이 산출하는 결과 자체가 의미를
잃는다.

`slam_toolbox` 의 `async` 모드는 loop closure 가 일어나면 map 의 origin/resolution
이 갱신될 수 있다 — `MapMerger` 가 stale `ref_info` 를 들고 있으면 셀이 어긋난다.
실측에서는 `MERGE_COOLDOWN=15.0`s (`robot_agent_node.py:39`) 와 loop closure 주기가
충돌하지 않는지 확인이 필요하다.

---

## §3. Nav2 (DWB local planner + costmap stack)

| 항목 | 내용 |
|---|---|
| 보장 | `nav2_msgs/NavigateToPose` action 수락 시, free 셀 목표면 도달 또는 `ABORTED/FAILED` 반환. global·local costmap 을 `/{ns}/map` 기반으로 갱신 |
| 가정 | 목표 `pose.position` 이 costmap 범위 내, free 셀 (≤50) 이거나 inflation 외부. `map → base_footprint` TF 유효. SLAM map (§2) 인코딩 정상 |
| 깨지면 증상 | 목표가 unknown(-1) 위면 즉시 ABORTED. global plan 이 끝없이 `Replanning...` 로그. 로봇이 inflation layer 안에서 제자리 회전 |
| 빠른 검증 | `ros2 action send_goal /tb3_0/navigate_to_pose nav2_msgs/action/NavigateToPose '...'`, `ros2 topic echo /tb3_0/local_costmap/costmap_updates` |

본 stack 은 `_check_goal_validity` (`robot_agent_node.py:497`) 가 목표 셀 주변 `(11x11)`
이 모두 known 으로 채워지면 자체 취소를 건다. 즉 Nav2 자체의 ABORTED 외에도 상위
FSM 이 한 번 더 거른다.

Nav2 의 costmap 갱신 주기는 SLAM map publish 주기와 독립적이다. `_local_map_cb`
가 들어오는 즉시 본 stack 은 새 frontier 를 계산하지만 (`robot_agent_node.py:108-109`),
Nav2 의 global plan 은 따로 갱신된다 → frontier 가 사라진 좌표를 향해 잠시 진행할
수 있고, 이때 `_check_goal_validity` 의 unknown 부재 검출이 발동해 취소된다. 즉
"한 박자 늦은" 갱신이 깨진 동작이 아니라 설계 동작이다.

---

## §4. `FrontierDetector` (`perception/frontier_detector.py`)

| 항목 | 내용 |
|---|---|
| 보장 | `detect(map_data)` 가 frontier 클러스터 중심점 리스트 `[(row, col), ...]` 반환. 각 점은 (i) free 셀 위에 있고, (ii) 반경 `_has_adjacent_unknown` 내 unknown 셀이 있고, (iii) 군집 크기 ≥ `MIN_CLUSTER_SIZE=3` |
| 가정 | 입력 `map_data` 가 SLAM (§2) 인코딩을 따른 2D `int8` 배열. `cv2`, OpenCV Sobel 가용 |
| 깨지면 증상 | 빈 리스트만 반환되어 EXPLORE 상태인데도 frontier marker 가 사라짐. 또는 occupied 셀을 frontier 로 잘못 잡아 Nav2 가 즉시 ABORTED |
| 빠른 검증 | `ros2 topic echo /tb3_0/frontiers --once`. marker 비어 있으면 `_snap_to_free`/`_has_adjacent_unknown` 의 reject 횟수를 로그로 |

상수: `SOBEL_THRESHOLD=20`, `OBSTACLE_INFLATE=5`, `MIN_CLUSTER_SIZE=3`
(`frontier_detector.py:17-19`). `MIN_CLUSTER_SIZE` 가 작아지면 LiDAR 노이즈에서
나온 1-2 셀 unknown 패치까지 frontier 로 잡혀 Nav2 가 부정 목표로 진동한다.

본 모듈은 입력 맵을 `int8` 인 그대로 받고, 내부에서 `uint8 tri-value`
(`128/255/0`) 로 재인코딩한 뒤 OpenCV `cv2.Sobel` (커널 3x3) 로 edge 추출 →
`OBSTACLE_INFLATE` 크기로 occupied 팽창 후 edge 에서 제거 → connected components
→ `_snap_to_free` 와 `_has_adjacent_unknown` 의 2중 검증을 통과한 centroid 만
반환 (`frontier_detector.py:42-92`). 검증 두 단계 모두 통과해야 하는 이유는
`(map_data == -1)` 인 영역의 경계가 free-occupied 경계와 섞일 수 있어서다.

---

## §5. `MapMerger` (`perception/map_merger.py`)

| 항목 | 내용 |
|---|---|
| 보장 | `merge(local_maps, ref_info)` 가 통신 가능한 로봇들의 local map 을 `ref_info` (기준 해상도·origin) 위에 합성한 `(h, w)` `int8` 배열 반환. **셀 우선순위 `occupied(>50) > free(0..50) (min) > unknown(-1)`**. 두 후처리: 고립 occupied 노이즈 제거 (`_remove_isolated_occupied`, 8-이웃 occupied <2), 고립 unknown 채움 (`_fill_isolated_unknown`, 8-이웃 free ≥6) |
| 가정 | 모든 local map 은 동일 `map` frame 좌표계 (TF 정상 + SLAM 정상). `ref_info` dict 가 `height/width/resolution/origin_x/origin_y` 키 보유 |
| 깨지면 증상 | merged map 의 셀 좌표가 어긋나 벽이 두 줄로 그려짐. 후처리 임계 (`<2`, `>=6`) 가 LiDAR 노이즈 패턴과 충돌하면 진짜 벽 일부가 free 로 사라짐 |
| 빠른 검증 | `ros2 topic echo /tb3_0/merged_map --once`. RViz `Map` display 에서 두 로봇 위치 시 이중 벽 확인 |

merged map 은 두 곳에서 쓰인다. (i) FSM K-means 영역 재분배 (`_run_kmeans_and_assign`,
`robot_agent_node.py:349`), (ii) Phase 2 이후 TaskAllocator 입력 `M_t` (§9).
따라서 MapMerger 가 깨지면 frontier 시각화는 멀쩡해도 영역 분배가 망가지고,
나중에는 VLM allocator 의 시각 입력이 오염된다.

후처리 임계 (`_remove_isolated_occupied` 의 `<2`, `_fill_isolated_unknown` 의
`>=6`) 는 LiDAR noise 분포에 튠된 상수다. SLAM 출력 인코딩이 바뀌거나 LiDAR
range/density 가 달라지면 두 값 모두 재튜닝이 필요하다. 본 연구는 sim 한정이라
이 값을 stack 고정으로 둔다.

---

## §6. `ExplorationPlanner` (`core/exploration_planner.py`)

K-means 영역 분할 + 식 (6)/(7) 기반 frontier 할당. 본 연구의 **현재 fallback** 이며
de-scoped 한 stack 일부.

| 항목 | 내용 |
|---|---|
| 보장 | `kmeans_partition(...)` 이 `num_robots` 개 disjoint 셀 집합 `zones` 반환 + `cluster_centers[i]` 갱신 (auction tie-break: cost 오름차순, 동률 시 robot index). `assign_targets(world_frontiers, robots, map_info)` 가 식 (6) `F_kp = ‖f_p − x_k‖ + Δ·‖f_p − c_k‖` (`f_p ∉ ζ_k`) / `‖f_p − x_k‖` (`f_p ∈ ζ_k`) 의 argmin 으로 `{robot_id: (tx, ty)}` 반환. `assigned_keys` 로 동일 frontier 가 두 로봇에 동시 할당되지 않음 (`exploration_planner.py:169`) |
| 가정 | `world_frontiers` 가 월드 좌표 free 셀 위 점. 각 robot dict 에 `id/x/y/navigating/visited/zone_cells/failed_goals` 키. `Δ = DELTA = 8.0` 이 영역 외부 패널티 (`exploration_planner.py:21`). `VISITED_RADIUS = 0.8` 이내 frontier 는 visited 로 reject (`exploration_planner.py:22, 187`) |
| 깨지면 증상 | 두 로봇이 같은 frontier 로 동시 출발. `cluster_centers` 가 (0,0) 인 채로 유지되어 식 (6) 의 두 번째 항이 항상 같은 페널티 부여. unknown 1500 → 2000 셀 이상에서 K-means 가 sample 한 영역 외부만 잡혀 zone 이 텅 빔 |
| 빠른 검증 | `ros2 topic echo /kmeans_assignment --once` 후 zones 셀 수 합 ≈ merged_map 의 unknown 셀 수 확인. 두 frontier marker 같은 점에 겹치는지 RViz 확인 |

3-단 fallback 구조 (1단: visited+failed 제외, 2단: visited 무시·failed 만, 3단:
모든 제약 무시 최근접) 가 `exploration_planner.py:182-225` 에 박혀 있다. 본 연구의
2-단 VLM fallback (§9) 과 이름은 비슷하지만 의미가 다르다 — 여기는 frontier 가
거의 모두 visited/failed 일 때 동일 frontier set 내에서 제약을 푸는 것이고, §9 은
**서로 다른 allocator 사이의 fallback** 이다.

`kmeans_partition` 의 unknown sample 상한이 `2000` (`exploration_planner.py:62-64`)
으로 박혀 있다 — 그 이상이면 random subsample 한 뒤 K-means 가 돌아간다. 큰 맵
에서는 cluster center 의 분산이 호출마다 달라지므로 (random_state=42 임에도)
auction 결과가 다를 수 있다. 결정성이 필요하면 subsample 직전에 numpy seed 재고정
이 필요하다.

---

## §7. `RendezvousManager` (`core/rendezvous_manager.py`)

| 항목 | 내용 |
|---|---|
| 보장 | `compute_rendezvous_point(centers, sizes, map_data, ...)` 가 식 (8) `x_r = Σ‖ζ_j‖·c_j / Σ‖ζ_j‖` 의 가중 중심 (`rendezvous_manager.py:83-86`) 을 계산하고, 결과 셀이 occupied/unknown 이면 `_snap_to_free` 로 Moore 8-이웃 나선 탐색으로 가장 가까운 free 셀로 보정. `check_proximity` 가 임의 로봇 쌍 거리 `≤ merge_distance` 이면 True. `select_route_policy` 가 식 `R_φ = min_φ φ(p_m + γ·n_unk) + (1-φ)p_k` 의 두 후보 비용을 비교 |
| 가정 | `cluster_centers` 가 월드 좌표, `cluster_sizes` 가 동일 길이 양수 리스트. `merge_distance=2.0`, `rendezvous_period=60.0`, `gamma=0.5` (`rendezvous_manager.py:26-30`) 가 시나리오에 맞게 튠 |
| 깨지면 증상 | cluster_sizes 합이 0 → rendezvous point `(0,0)` 반환되어 모든 로봇이 원점으로 몰림. `_snap_to_free` 의 `search_radius=20` 그리드 셀 내에 free 셀이 없으면 occupied 위 좌표 반환 → Nav2 ABORTED |
| 빠른 검증 | RViz `Pose` display 에 rendezvous 점 표기 후 free 셀 위인지 육안. `gamma` 변화 시 `select_route_policy` 의 use_shortest 비율이 바뀌는지 단위 테스트 |

본 연구는 §7 의 rendezvous 점 선정 자체를 **VLM 으로 대체하지 않는다 (RQ3
de-scope, `research-plan.md §1` 참조)**. 즉 식 (8) 결과는 본 연구 평가 동안에도
참값으로 가정한다.

식 (8) 의 가중 중심은 식 `argmin_r Σ‖ζ_j‖·‖x_r − c_j‖` 의 닫힌해가 아니라 그
2차 변형 `argmin_r Σ‖ζ_j‖·‖x_r − c_j‖²` 의 해다. 즉 본 구현은 L2² 비용에 대해
가중 평균을 반환하며, 원 식 (L1·L2 mix 가능) 의 정확한 minimizer 가 아닐 수 있다.
실용 정확도는 충분하지만, 식 (8) 의 정확한 해법이 필요한 비교에서는 명시할 것
(`paper-notes.md §1.6` 보강 권장).

---

## §8. `RobotAgent` FSM 전이 invariant (`nodes/robot_agent_node.py`)

| 항목 | 내용 |
|---|---|
| 보장 | 상태 집합 `{INIT_SCAN, EXPLORE, RENDEZVOUS}` (`robot_agent_node.py:67, 397-410`; 순수 FSM 클래스는 `INIT_MERGE/DONE` 도 정의 — `core/robot_state_machine.py:18`). `INIT_SCAN → EXPLORE` 는 `_init_scan_start` 부터 8.0초 경과 시 (`robot_agent_node.py:398-405`). `RENDEZVOUS → EXPLORE` 는 `_rv_start_time` 부터 `RENDEZVOUS_TIMEOUT=30.0`초 경과 시 (`robot_agent_node.py:42, 408-410`). `EXPLORE` 상태에서만 `_plan` 이 Nav2 goal 을 보낸다 (`robot_agent_node.py:416-419`) |
| 가정 | TF (`tf_buffer.lookup_transform`) 가 `map → tb3_i/base_footprint` 를 0.2초 timeout 으로 받아옴 (`robot_agent_node.py:311-322`). `COMM_RANGE=3.0`m, `MERGE_COOLDOWN=15.0`s, `PLAN_PERIOD=3.0`s, `BLACKLIST_TTL=30.0`s, `MERGE_PERIOD=2.0`s (`robot_agent_node.py:38-43`) |
| 깨지면 증상 | INIT_SCAN 에 머무름 → frontier marker 안 뜸. RENDEZVOUS 도착 못한 채 timeout → EXPLORE 로 강제 복귀했는데 zone_cells 가 비어 있어 식 (6) 의 두 번째 항이 무한대처럼 작용. 통신 범위 안인데 `in_comm_robots` 가 비어 merge 안 일어남 |
| 빠른 검증 | `ros2 topic echo /tb3_0/agent_state --once` (없으면 로그 grep). `ros2 param list /tb3_0/robot_agent_node` |

invariant 추가: 한 시점에 `navigating==True` 이면 `_plan` 이 새 frontier 를
선택하지 않는다 (`robot_agent_node.py:421-424`). 즉 한 로봇은 한 시점에 ≤1개
goal 만 들고 있다.

본 stack 의 순수 FSM 클래스 (`core/robot_state_machine.py:18`) 는 `INIT_MERGE`,
`DONE` 까지 5-state 로 정의되어 있으나, ROS 노드 `robot_agent_node` 는 실제 운영
에서 `INIT_SCAN/EXPLORE/RENDEZVOUS` 의 3-state 만 사용한다. 두 정의가 어긋난 것은
의도된 단순화이지만 코드 사실로 명시해 둔다.

`SPAWN_POSES` (`robot_agent_node.py:46-50`) 는 launch 파일의 spawn 좌표와 같아야
한다. 본 stack 은 spawn 좌표를 신뢰해서 SLAM 의 `map` 원점을 정합하므로 launch
파일을 바꿀 때 두 곳을 동시에 수정해야 한다.

---

## §9. `TaskAllocator` 가 호출자에게 보장해야 할 것 (sharpened)

본 연구의 산출물. 현재 `core/task_allocator.py:11-33` 의 `allocate()` 는 `{}` 만
반환하는 스텁이고, `nodes/task_manager_node.py:17-21` 은 logger only 스켈레톤이다.
따라서 §9 은 **현재 stack 상태가 아니라, Phase 4 종료 시점에 본 모듈이 호출자
(`task_manager_node`, 평가 스크립트, 다른 로봇의 FSM) 에게 보장해야 할 계약** 이다.

> **Disambiguate (필수 1줄):** 코드 변수명의 `task` 는 본 contract 의 semantic
> task `ω_j` 로 의미 확장된다. 현재 `core/task_allocator.py` 의 `task` 는 식 (12) 가
> 가정한 `(좌표, duration)` 튜플 자리이며 의미적 차원이 없다. 자세한 framing 은
> `research-plan.md §2`.

### 9.1 입력 (sharpened)

| 기호 | 의미 | 출처/현재 위치 | Phase 2 확장 |
|---|---|---|---|
| `M_t` | 시점 `t` 의 merged 관측 union 맵 (이미지 채널) | `robot_agent_node.merged_map` (`robot_agent_node.py:75`) | 그대로 |
| `{s_i}` | 이기종 로봇 상태 `{battery, capability_set, max_speed, coverage_percentage}` | 현재 FSM 상태문자열만 (`robot_agent_node.py:67`) | `/{ns}/agent_state` 메시지 필드 확장 |
| `{s_i^last}` | 부재 로봇 last-known 상태 | TBD | Phase 2 신규: 마지막 합류 시점 스냅샷 캐시 |
| `Ω` | semantic task 집합 `{ω_j = (p_j, ℓ_j, I_j, μ_L^j)}` — 위치 / label / 긴급도 / 필요 역량 | TBD | Phase 2 신규 메시지 타입 |
| `π` | 자연어 high-level policy ("인명구조 최우선" 등) | TBD | 신규 ROS parameter |

**omniscient map 절대 금지.** `M_t` 는 관측 union 으로 한정하며, 안 가본 방은 -1
(unknown) 로 남는다. ground-truth Gazebo map 을 직접 식기에 넣으면 본 연구의
"통신 단절 가정" 자체가 무너진다.

### 9.2 출력

JSON `a: {robot_id: task_id_or_None}`.
- key 는 `int` robot_id (네임스페이스의 `tb3_i` 와 1:1).
- value 는 `int` task_id 또는 `None` (현재 통신 안 되는 로봇 + 가용 task 없는
  로봇 모두 `None`).
- task_id 는 `Ω` 의 인덱스 (또는 `ω_j.id` 필드).

### 9.3 하드 제약 (filter 단계, VLM 호출 전후 모두 적용)

| 제약 | 정의 |
|---|---|
| capability filter | `μ_L^j ⊄ capability_set_i` 인 (robot, task) 쌍은 출력에 절대 등장 안 함 |
| battery filter | task `ω_j` 도달 + 임무 수행 추정 에너지가 `battery_i` 보다 크면 제외 |
| 통신 filter | `i ∉ C` (현재 연결 그룹 밖) 이면 `a[i] = None` 강제 |

이 hard filter 는 VLM 의 hallucination (없는 task 생성, 역량 미달 로봇 배정) 을
사후 검증 없이도 막는 1차 방어선이다. COMRES-VLM 의 waypoint reachability check 와
같은 역할이며, geometric verifier 가 없는 task allocation 영역에서 이를 대체한다.

### 9.4 호출 시점

- **랑데부 시점 (1회, 서버측)**. `RobotAgent` FSM 이 RENDEZVOUS 상태에 들어가
  K-means assignment 가 끝난 직후 1회 호출 (`robot_agent_node.py:349` 자리에 hook).
- **robot 측 연산 overhead = 0**. 각 로봇은 결과 JSON 만 수신.
- 폴링 X. 통신이 끊겼다 다시 모이는 다음 랑데부까지 동일 할당 유지.

### 9.5 2-단 Fallback 계약 (서로 다른 allocator 사이의 fallback)

```
VLM allocator
  ├─ timeout (network) → Tier 1
  ├─ 출력 hard filter 검증 실패 (capability/battery 위반) → Tier 1
  ├─ JSON 파싱 실패 / 출력 형식 위반 → Tier 1
  └─ 정상 → 출력 그대로

Tier 1: weighted-sum 할당 (식 (12) 포팅)
  └─ task 0개·robot 0개 등 입력 degenerate → Tier 2

Tier 2: exploration_planner.assign_targets() frontier 할당
        (마지막 보루. 의미적 차원 손실 감수)
```

Tier 2 까지 떨어지면 본 연구의 "semantic" 차원은 잃는다. 평가 스크립트는
`fallback_tier ∈ {0, 1, 2}` 를 매 호출마다 로깅해 fallback rate 분리 측정.

### 9.6 검증 invariant (한 줄 명령으로 체크 가능)

- **i1 (no duplicate):** 어떤 task `j` 도 두 robot 에 동시 할당 안 됨.
  `len({a[i] for i in a if a[i] is not None}) == len([a[i] for i in a if a[i] is not None])`.
- **i2 (capability respected):** 출력에 capability filter 위반 쌍 없음.
  hard filter 가 입력 전에 적용되었으므로 사후 재검증으로도 통과해야 함.
- **i3 (battery feasible):** 같은 의미로 battery filter 사후 재검증 통과.
- **i4 (disconnected → None):** `i ∉ C` 이면 반드시 `a[i] is None`.
- **i5 (hallucination 차단):** `a[i] = j` 일 때 `j ∈ {ω.id for ω in Ω}`. 입력
  Ω 에 없는 task id 가 등장하면 invariant 위반 → 즉시 Tier 1 회귀.

### 9.7 제거된 항목 (invariant 가 될 수 없는 것)

다음은 본 contract 에 **명시적으로 제외**한다:

- **"VLM API latency < 3s 보장"** — 폐쇄형 GPT-4o API 는 응답시간을 호출자가
  보장할 수 없다. invariant 대신 **timeout 시 Tier 1 fallback** 으로 대체.
- **"VLM 출력의 의미적 정확성 보장"** — 정답이 없는 영역. 평가 지표 (`J_pw`,
  capability-match rate 등, `research-plan.md §6`) 로 사후 측정만 가능.
- **"모델 reproducibility"** — GPT-4o 스냅샷 비결정성. snapshot 고정 + N회 반복
  분산 보고로 invariant 대신 절차로 다룬다.

### 9.8 호출자 측 책임

`task_manager_node` 가 본 모듈을 호출할 때 반드시 한다:

1. `M_t` 가 omniscient 아닌지 assert (unknown 셀 count > 0).
2. `Ω` 의 task id 가 모두 unique 한지 assert.
3. fallback tier 를 결과와 함께 메타데이터로 publish (평가 로깅용).
4. hard filter 통과 못 한 (robot, task) 쌍을 따로 로깅 (capability 누락 분석).

---

## §10. Sanity-check 한 줄 명령 모음

stack 이 살아 있는지 빠르게 확인하는 명령들. 본 문서의 모든 §의 "빠른 검증" 컬럼
요약.

```bash
# SLAM (§2)
ros2 topic hz /tb3_0/map               # ≥ 1 Hz 기대
ros2 topic hz /tb3_0/scan              # ≥ 10 Hz 기대
ros2 run tf2_tools view_frames         # map → odom → base_footprint 사슬 확인

# Nav2 (§3)
ros2 action list | grep navigate_to_pose
ros2 topic echo /tb3_0/local_costmap/costmap_updates --once

# FrontierDetector (§4)
ros2 topic echo /tb3_0/frontiers --once     # MarkerArray 비어 있지 않은지

# MapMerger (§5)
ros2 topic echo /tb3_0/merged_map --once    # info.width/height 가 local 보다 크거나 같은지

# ExplorationPlanner (§6)
ros2 topic echo /kmeans_assignment --once   # zones / centers / sizes JSON 검증

# RendezvousManager (§7)
# (직접 노출 토픽 없음, RobotAgent 가 내부적으로 호출)
ros2 topic echo /rendezvous_command --once

# RobotAgent FSM (§8)
ros2 param list /tb3_0/robot_agent_node     # robot_id / robot_ns / num_robots
ros2 topic echo /tb3_0/agent_state --once   # 'EXPLORE' 기대

# TaskAllocator (§9) — Phase 4 종료 후
ros2 topic echo /task_allocation --once     # JSON {robot_id: task_id_or_null}
ros2 topic echo /task_allocation_meta --once  # fallback_tier 등 메타
```

본 stack 의 모듈 책임 매트릭스는 `architecture.md §7`, 토픽·메시지 시그니처
전수는 `api-reference.md`. 식 (6) (8) (12) 의 원문 mapping 은 `paper-notes.md §1.4-1.7`.
