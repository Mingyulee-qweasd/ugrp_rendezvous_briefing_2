# Onboarding

처음 합류한 사람이 "코드가 실제로 도는 것"을 5분 안에 확인하고 연구 모듈에 손을 대기 시작하는 지점까지 안내한다. 운영 invariant 와 큰 그림은 본 문서에서 다루지 않는다 (`CLAUDE.md`, `docs/architecture.md` 참조).

---

## §0. 전제 — README 직후 단계

본 문서는 `ugrp_ws1/README.md` 의 다음 단계가 **이미 끝났다고 가정**한다.

- Docker / Docker Compose 설치
- `xhost +local:docker` (GUI 권한)
- 이미지 빌드: `docker build -t tb3_humble:latest ./docker/`
- 워크스페이스 빌드: `colcon build --symlink-install`

위 단계는 `ugrp_ws1/README.md §사전 요구사항 ~ 처음 세팅` 참조. 본 문서는 그 다음, "내가 처음 launch 를 띄울 때 무엇을 확인해야 하는가"를 다룬다.

---

## §1. 첫 빌드 & 첫 launch (5분 안에)

호스트 터미널 1:

```bash
cd /home/aprl/ayun/exploration/ugrp_ws1
docker compose up -d
docker compose exec ros2_humble bash
```

컨테이너 안에서:

```bash
source /ros2_ws/install/setup.bash
ros2 launch multi_explorer multi_explore_decentralized.launch.py
```

**왜 `multi_explore_decentralized`부터인가:** virtual sim 기반이라 Gazebo 물리·렌더링 비용이 없다. 노드·토픽 그래프와 FSM 동작만 빠르게 확인하기에 적합. Gazebo 변형은 디버깅이 끝난 뒤로 미룬다.

---

## §2. Verification 체크리스트

컨테이너 안에서 새 터미널을 열어 (`docker compose exec ros2_humble bash` 후 `source /ros2_ws/install/setup.bash`) 아래를 순서대로.

**(1) 토픽 그래프가 살아있는가**

```bash
ros2 topic list | grep tb3_0
```

`tb3_0` namespace 안에 7개 이상 토픽 (map, agent_state, frontiers, merged_map, cluster_info, astar_path, visited_path 등) 이 보여야 한다. 없으면 launch 가 활성화 단계에서 멈춘 것.

**(2) FSM 이 INIT_SCAN → EXPLORE 로 전이하는가**

```bash
ros2 topic echo /tb3_0/agent_state --once
```

- launch 직후 ~8초 동안 `INIT_SCAN`
- 8초 뒤 `EXPLORE` 로 전환

이 전이는 `robot_agent_node.py:398-402` 의 `_tick()` 에서 8초 elapsed 조건으로 일어난다.

**(3) K-means 클러스터 정보가 publish 되는가**

```bash
ros2 topic echo /tb3_0/cluster_info --once
```

`EXPLORE` 진입 후 약 12초쯤 (PLAN_PERIOD=3.0 의 누적 + 첫 plan 호출) JSON 형태의 클러스터 정보가 한 번 흐른다.

**(4) 노드 3개가 다 떠 있는가**

```bash
ros2 node list | grep robot_agent
```

세 줄이 떠야 한다 (tb3_0/1/2 각각의 `robot_agent_node`).

**(5) Nav2 action 서버가 살아있는가**

```bash
ros2 action list | grep navigate_to_pose
```

`/tb3_0/navigate_to_pose`, `/tb3_1/...`, `/tb3_2/...` 세 개.

**(6) 로그에서 K-means 가 적어도 1회 실행됐는가**

launch 터미널에서 다음 형태의 로그를 찾는다:

```
[tb3_X] K-means 실행 + 할당 전파 (참여: [...], 내 영역: N셀)
```

해당 로그는 `robot_agent_node.py:390-391` 에서 출력된다. 한 번도 보이지 않으면 frontier 분배가 시작 안 된 것.

---

## §3. RViz 에 추가할 displays

`rviz2` 를 컨테이너 안에서 띄운 뒤 다음 6종을 등록한다 (Fixed Frame: `map`).

| Display | Topic / Type | 비고 |
|---|---|---|
| TF | (built-in) | 로봇별 frame tree |
| Map | `/{ns}/merged_map`, transient_local QoS | 본 연구의 입력 `M_t` 시각화 |
| MarkerArray | `/{ns}/frontiers` | 검출된 frontier |
| Path | `/{ns}/astar_path` | 단기 path |
| Path | `/visited_path/{ns}` | 누적 trajectory |
| RobotModel | `/{ns}/robot_description` | 색상으로 `tb3_0/1/2` 구분 |

`merged_map` 의 QoS 는 **transient_local** 이어야 한다. default 로 두면 늦게 띄운 RViz 가 메시지를 받지 못한다.

---

## §4. README 에 없는 함정

**(a) `/{ns}/merged_map` 이 계속 빈 채로 남는다**

- 원인 후보 1: `received_maps` 가 비어 있음 → 다른 로봇 맵이 한 번도 도착 안 함
- 원인 후보 2: spawn offset 이 어긋나서 merge 결과가 origin 밖으로 빠짐
- 확인 위치: `robot_agent_node.py:186` 의 `tb3_X 의 맵 수신` 로그. 이 로그가 0회면 통신 자체가 안 되는 것.

**(b) `Failed to find a planner server` (Nav2 controller_server)**

- 원인: SLAM lifecycle activate 타이밍. launch 안에서 SLAM/Nav2 가 각각 다른 delay (대략 5초, 8초, 12초) 로 활성화되는데, 이 순서가 어긋나면 Nav2 가 SLAM 의 map 을 못 잡고 planner 가 죽는다.
- 1차 대응: launch 를 한 번 더 띄워본다. 2차: delay 값을 키운다.

**(c) 컨테이너 재진입 시 매번 source 가 필요하다**

- `docker compose exec ros2_humble bash` 로 들어올 때마다 `source /ros2_ws/install/setup.bash` 를 다시 해야 `ros2 launch multi_explorer ...` 가 인식된다. shell rc 에 박아두지 않은 의도된 상태.

**(d) GPU 가 없는데 Gazebo 변형을 띄우려 한다**

- `multi_explore_decentralized.launch.py` (virtual sim) 로 시작하라는 §1 의 권고가 이 함정 회피용이다. Gazebo 변형은 별도 launch (`gazebo_decentralized.launch.py`) 이며 렌더링 부담이 크다.

---

## §5. 코드 만지기 시작점

처음 손대기 가장 좋은 진입점은 **연구 모듈 stub** 두 개다.

| 파일 | 줄 수 | 역할 |
|---|---|---|
| `core/task_allocator.py` | 33줄 stub | `allocate()` 의 빈 `return {}` 만 채우면 연구가 시작된다 |
| `nodes/task_manager_node.py` | 17-21 logger only | `TaskAllocator` 를 들고 있는 ROS hook 자리 |

현재 fallback 할당은 `core/exploration_planner.py:139 assign_targets()` 가 담당한다 (frontier 기반 area coverage). `task_allocator.py` 가 비어 있는 동안은 이 함수가 모든 분배를 처리한다.

`task_allocator.py` 의 의미는 본 연구에서 semantic task (화재·부상자·인질 등) 로 확장된다. 코드 변수명이 `task` 라고 적혀 있어도 현재 코드는 식(12) 의 `(좌표, duration)` 튜플 자리이지 본 연구의 semantic task 가 아니다. 자세한 방향성과 disambiguate 는 `docs/research-plan.md §2` 참조.

**가장 작은 첫 PR 후보:**

- `TaskAllocator.allocate()` 가 `robot_positions` 길이만큼의 dict 를 돌려주도록 mock 구현 (예: 라운드로빈) → 단위 테스트 추가 → `nodes/task_manager_node.py` 에서 한 번 호출해서 로그로 결과 출력

이 정도면 stack 을 깨지 않고 연구 모듈의 publish/subscribe 통로를 깔 수 있다.

---

## §6. 다음에 읽을 문서

- `docs/architecture.md` — 노드·토픽 그래프, 모듈 책임, 시스템 전체 그림
- `docs/module-contracts.md` — 각 모듈의 입/출력과 "정확함" 의 정의 (TaskAllocator §9 포함)
- `docs/research-plan.md` — 본 연구의 RQ, ablation, Phase 로드맵, 평가 지표
- `docs/api-reference.md` — 토픽·service·action 의 풀 레퍼런스
- `CLAUDE.md` (저장소 루트) — 운영 invariant. **글로벌** `~/.claude/CLAUDE.md` 와 별개
- `docs/paper-notes.md` — IROS 2022 식 매핑, COMRES-VLM 비교

읽는 순서 권장: onboarding → architecture → research-plan → module-contracts → 필요 시 api-reference, paper-notes.
