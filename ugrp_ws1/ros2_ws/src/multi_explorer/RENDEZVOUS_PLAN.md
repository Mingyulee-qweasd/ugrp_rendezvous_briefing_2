# 랑데뷰 로직 개선 계획

> **작성일:** 2026-06-17  
> **상태:** 설계 완료 · 코드 재검증 정정 3건 반영 (2026-06-17) · 구현 대기  
> **대상 파일:**
> - `multi_explorer/nodes/robot_agent_node.py` (주 수정)
> - `multi_explorer/nodes/coordinator_node.py` (보조 수정)

---

## 정정 이력 (2026-06-17 코드 재검증)

구현 직전 실제 코드 대조로 발견·반영한 3건. 본문에 `[정정]` 으로 표시.

1. **[치명] RENDEZVOUS tick 에 "도착 감지" 블록 보존** — 기존 line 597-604 가
   `rv_arrived=True` 를 세팅하는 유일한 코드. 누락 시 분기 ②(전원 만남 조기 복귀)가
   죽어 매 사이클 TRAVEL_WINDOW 120초를 전부 소진한다(데드락은 아님, ①이 종료).
2. **[이슈] `_received_shared_map_cb` 제거 범위 = line 243-249** — cooldown 체크
   (`_time.time()`/`MERGE_COOLDOWN`/`last_merge_time`)까지 함께 삭제해야 dangling 참조가
   안 생긴다.
3. **[이슈] `_enter_rendezvous()` 에 spin 강제종료 가드 이관** — 기존 `_rv_command_cb`
   line 261-263. 누락 시 cluster spin 도중 자율 트리거 → cmd_vel 동시 발행 충돌.

> 검증 통과: 문제 3+5 의 `(row,col)` 사이클 간 재사용 안전(oracle/merged 맵 geometry 가
> full-map 고정), bootstrap `(0,0)` 도달 가능(ROBOT_STARTS 원점) + 첫 만남 full-meeting 보장.

---

## 배경 및 목표

현재 시뮬레이션은 3대 로봇(tb3_0, tb3_1, tb3_2)이 자율 탐사를 수행하며 주기적으로 랑데뷰 지점에 모여 지도를 합성하고 탐사 구역을 재배분한다. 발견된 문제점은 크게 5가지다.

**핵심 목표:**
- 로봇들이 외부 coordinator 없이 스스로 랑데뷰 타이밍을 결정 (진정한 decentralized)
- 3대 중 1대가 랑데뷰에 불참해도 나머지 2대가 올바르게 동작
- 랑데뷰 지점에서의 정보 교환 시점에만 맵 합성/K-means 실행

---

## FSM 상태 흐름

```
INIT_SCAN (8초 제자리 스캔)
    ↓
EXPLORE ──────────────────────────────────── (120초 탐사)
    ↓ (자율 트리거: 120초 경과)
RENDEZVOUS ───────────────────────────────── (최대 120초 이동+대기)
    ↓ (윈도우 종료 또는 전원 만남 5초 후)
EXPLORE ──────────────────────────────────── (다음 사이클)
    ...
```

총 사이클: 탐사 ~120초 + 랑데뷰 최대 120초 = 약 4분/사이클

---

## 문제 1: 맵 공유·합성·K-means를 RENDEZVOUS 상태에서만 허용

**현재 문제:** EXPLORE 중 로봇들이 우연히 통신 범위(3m) 안에 들어오면 맵 교환과 K-means가 트리거된다.

**목표:** 랑데뷰 지점에서의 정보 교환 시점에만 맵 교환/합성/K-means 실행.

### 수정 위치

**① `_publish_shared_map()` (line 481)** — RENDEZVOUS 상태 가드 추가
```python
def _publish_shared_map(self):
    if self.state != 'RENDEZVOUS':   # 추가
        return
    ...  # 이하 기존 코드 그대로
```

**② `_received_shared_map_cb()` (line 225)** — RENDEZVOUS 상태 가드 + K-means 트리거 제거
```python
def _received_shared_map_cb(self, msg, sender_id):
    if self.state != 'RENDEZVOUS':   # 추가 (comm range 체크보다 앞에)
        return
    if sender_id not in self.in_comm_robots:
        return
    ...  # 맵 저장만 수행
    # [정정] cooldown+K-means 트리거 블록(line 243-249) 전체 삭제 → RENDEZVOUS tick 처리
    #        (now=_time.time(), MERGE_COOLDOWN, last_merge_time 동반 제거)
```

**③ `_do_merge()` (line 340)** — RENDEZVOUS 상태 가드 추가
```python
def _do_merge(self):
    if self.state != 'RENDEZVOUS':   # 추가
        return
    ...  # 이하 기존 코드 그대로
```

**결과:**
| 상태 | shared_map 발행 | 수신 처리 | merge | K-means |
|---|---|---|---|---|
| EXPLORE | ❌ | ❌ | ❌ | ❌ |
| RENDEZVOUS | ✅ (5초 주기) | ✅ | ✅ (2초 주기) | ✅ (윈도우 종료 시 1회) |

---

## 문제 2 + 4: 완전 자율 decentralized 랑데뷰 타이밍

**현재 문제:**
- coordinator가 120초마다 `/rendezvous_command`를 broadcast → 진정한 decentralized가 아님
- 랑데뷰 지점 도착 후 최대 30초 대기, 3회 재시도 로직이 복잡하고 불안정

**해결 방향:** 각 로봇이 RENDEZVOUS 진입 시각을 기록해 다음 트리거 시각을 자체 계산.

### 사이클 타이밍 설계

```
RENDEZVOUS 진입 시각 = rv_start_time
다음 RENDEZVOUS 트리거 시각 = rv_start_time + TRAVEL_WINDOW + RENDEZVOUS_PERIOD
                            = rv_start_time + 120s + 120s
```

모든 로봇이 동일한 `rv_start_time`(±수초 오차)에서 출발하므로 coordinator 없이도 동기화된다.

### 상수 변경

```python
# 추가 (robot_agent_node.py 상단)
RENDEZVOUS_PERIOD = 120.0  # 탐사 시간 (초)
TRAVEL_WINDOW     = 120.0  # 랑데뷰 이동 + 대기 최대 시간 (초)

# 제거
# RENDEZVOUS_TIMEOUT, RV_MAX_RETRY (retry 로직 전체 제거)
```

### 신규 헬퍼: `_enter_rendezvous()`

```python
def _enter_rendezvous(self):
    if self.state != 'EXPLORE':
        return
    self.received_maps = {}                          # 이전 사이클 데이터 클리어
    self.state = 'RENDEZVOUS'
    self.rv_start_time = self.get_clock().now()
    self.rv_arrived = False
    self.rv_arrived_time = None
    # [정정] 진행 중 spin 강제 종료 + 정지 1회 — spin cmd_vel 과 랑데뷰 Nav 충돌 방지
    #        (기존 _rv_command_cb line 261-263 이관)
    if self._spin_end_time is not None:
        self._spin_end_time = None
        self.cmd_vel_pub.publish(Twist())
    # 다음 트리거 시각 계산 (이 함수에서 한 번만 설정)
    now_sec = self.rv_start_time.nanoseconds / 1e9
    self.next_rv_trigger_sec = now_sec + TRAVEL_WINDOW + RENDEZVOUS_PERIOD
    # 랑데뷰 지점으로 이동 시작
    if self.next_rv_point is not None:
        self._navigate_to(self.next_rv_point, reason='rendezvous')
        self.rv_target = self.next_rv_point
```

### 신규 헬퍼: `_to_explore()`

```python
def _to_explore(self):
    self._cancel_goal()        # Nav2 목표 즉시 취소
    self.state = 'EXPLORE'
    self.rv_target = None
    self.rv_arrived = False
    self.rv_arrived_time = None
    # next_rv_trigger_sec은 _enter_rendezvous()에서 이미 설정됨
```

### INIT_SCAN → EXPLORE 첫 전환 시

```python
now_sec = self.get_clock().now().nanoseconds / 1e9
self.next_rv_trigger_sec = now_sec + RENDEZVOUS_PERIOD
```

### `_tick()` EXPLORE 분기 — 자율 트리거 추가

```python
if self.state == 'EXPLORE' and self.next_rv_trigger_sec is not None:
    now_sec = self.get_clock().now().nanoseconds / 1e9
    if now_sec >= self.next_rv_trigger_sec and self.next_rv_point is not None:
        self._enter_rendezvous()
```

### `_tick()` RENDEZVOUS 분기 — 재작성 (기존 line 593-658 본문 전체 교체)

> **[정정 치명1]** 아래 "도착 감지" 블록은 `rv_arrived=True` 를 만드는 유일한 코드이자
> 분기 ② 의 전제다. 반드시 포함할 것. (기존 593-658 본문을 통째로 이 블록으로 교체)

```python
rv_elapsed = (self.get_clock().now() - self.rv_start_time).nanoseconds / 1e9
self._monitor_comm()        # my_pose + in_comm_robots 최신화 (분기 판정 전)

# ① 이동 윈도우 종료: 현재 통신 범위 내 로봇들과 K-means 후 복귀
if rv_elapsed >= TRAVEL_WINDOW:
    participants = sorted([self.robot_id] + list(self.in_comm_robots))
    if len(participants) >= 2 and participants[0] == self.robot_id:
        self._run_kmeans_and_assign(participants)
    self._to_explore()
    return

# ★ 도착 감지 (기존 597-604 보존) — rv_arrived 세팅 유일 지점
if self.rv_target is not None and not self.rv_arrived:
    dist_to_rv = math.hypot(self.my_x - self.rv_target[0],
                            self.my_y - self.rv_target[1])
    if dist_to_rv < 1.0:
        self.rv_arrived = True
        self.rv_arrived_time = self.get_clock().now()
        self.get_logger().info(f'[{self.ns}] 랑데뷰 지점 도착 — 통신 대기')

# ② 윈도우 내 전원(3대) 만남 → 5초 정보 교환 후 조기 복귀
if self.rv_arrived and self.rv_arrived_time is not None:
    comm_elapsed = (self.get_clock().now() - self.rv_arrived_time).nanoseconds / 1e9
    all_met = len(self.in_comm_robots) >= (self.num_robots - 1)
    if all_met and comm_elapsed > 5.0:
        participants = sorted([self.robot_id] + list(self.in_comm_robots))
        if participants[0] == self.robot_id:
            self._run_kmeans_and_assign(participants)
        self._to_explore()
        return
```

### `coordinator_node.py` 변경

주기적 RENDEZVOUS broadcast 로직 완전 제거. INIT_SCAN 스핀(8초)만 남김.
삭제 대상: `rv_pub`, `last_rv_time`, 120초 타이머 및 `/rendezvous_command` 발행 코드.

### 동기화 분석

| 로봇 | 상황 | 다음 트리거 기준 |
|---|---|---|
| A, B (전원 만남 → 조기 복귀) | `rv_start_time` + 240s | _enter_rendezvous()에서 이미 설정됨 |
| C (불참 → 윈도우 종료 복귀) | `rv_start_time` + 240s | 동일 — 모두 같은 기준점 |

rv_start_time 오차: INIT_SCAN 이후 수초 이내. 사이클이 반복돼도 누적되지 않음.

---

## 문제 3 + 5: 부분 만남 K-means 및 랑데뷰 지점 처리

**현재 문제:**
- 2대만 만났을 때 K-means를 3-means로 실행 → 로봇 C의 구역이 덮어씌워짐
- 다음 랑데뷰 지점이 부분 만남에서도 재계산됨 → C는 다른 지점으로 이동

**해결 방향:**
- `next_rv_point`는 전체 만남(3대)에서만 갱신
- 부분 만남 시: C의 기존 구역을 맵에서 제외한 뒤 2-means 실행

### 신규 인스턴스 변수

```python
self.last_all_zones: Dict[int, Set[Tuple[int,int]]] = {}
# 마지막 K-means 결과의 모든 로봇 zone 보관
# key: robot_id(int), value: set of (row, col) grid cells
```

### `_run_kmeans_and_assign()` 수정

```python
# ─── 전체 만남 (3대) ───────────────────────────────────────────
if len(valid_pids) == self.num_robots:
    planner = ExplorationPlanner(num_robots=len(valid_pids), seed=self.kmeans_seed)
    zones = planner.kmeans_partition(self.merged_map, res, ox, oy, robot_positions)

    rv_pt = self.rv_manager.compute_rendezvous_point(...)
    self.next_rv_point = rv_pt
    payload['next_rv'] = [float(rv_pt[0]), float(rv_pt[1])]

# ─── 부분 만남 (2대) ───────────────────────────────────────────
else:
    missing_pids = [pid for pid in range(self.num_robots) if pid not in valid_pids]
    map_for_kmeans = self.merged_map.copy()
    for pid in missing_pids:
        if pid in self.last_all_zones:
            for (row, col) in self.last_all_zones[pid]:
                h, w = map_for_kmeans.shape
                if 0 <= row < h and 0 <= col < w:
                    map_for_kmeans[row, col] = 100  # occupied → K-means 샘플링 제외

    planner = ExplorationPlanner(num_robots=len(valid_pids), seed=self.kmeans_seed)
    zones = planner.kmeans_partition(map_for_kmeans, res, ox, oy, robot_positions)
    # next_rv_point 변경 없음

# 공통: last_all_zones 갱신 (리더 측) — dict 전체 교체 금지, 항목별 업데이트
for idx, pid in enumerate(valid_pids):
    self.last_all_zones[pid] = set(zones[idx])
# 미참여 로봇(C)의 기존 항목은 자동 유지
```

### `_kmeans_assignment_cb()` 수정

```python
# zone 수신
if my_zone_key in zones_data:
    self.zone_cells = set(tuple(cell) for cell in zones_data[my_zone_key])

# last_all_zones 갱신 (비리더 측)
for pid_str, cells in zones_data.items():
    pid = int(pid_str)
    self.last_all_zones[pid] = set(tuple(cell) for cell in cells)

# next_rv_point: 전체 만남에서만 갱신
if 'next_rv' in data and len(participants) == self.num_robots:
    rv = data['next_rv']
    self.next_rv_point = (float(rv[0]), float(rv[1]))
```

### 동작 시나리오

```
전체 만남 (A+B+C):
  → 전체 맵 3-means → A:zone0, B:zone1, C:zone2
  → next_rv_point 갱신 → 모두 동일 rv_point 보유
  → last_all_zones = {A:zone0, B:zone1, C:zone2}

부분 만남 (A+B, C 불참):
  → merged_map에서 zone2(C의 기존 영역) 제외
  → 나머지 영역만 2-means → A:zone0', B:zone1'
  → next_rv_point 변경 없음 → C도 동일 rv_point 유지
  → last_all_zones = {A:zone0', B:zone1', C:zone2(유지)}

다음 RENDEZVOUS:
  → A, B, C 모두 동일 rv_point로 이동 ✓
```

---

## 검증 중 발견된 추가 버그

### 버그 1: `last_all_zones` 부분 갱신 시 C의 zone 손실

**원인:** dict comprehension은 새 dict를 생성하므로 `valid_pids`에 없는 C의 항목이 사라진다.

```python
# 잘못된 코드
self.last_all_zones = {pid: set(zones[idx]) for idx, pid in enumerate(valid_pids)}

# 올바른 코드
for idx, pid in enumerate(valid_pids):
    self.last_all_zones[pid] = set(zones[idx])
```

### 버그 2: `_to_explore()`에 `_cancel_goal()` 누락

**원인:** 기존 RENDEZVOUS 종료 코드는 항상 `_cancel_goal()`을 호출했으나 새 헬퍼에서 빠짐.  
**증상:** EXPLORE 복귀 후에도 로봇이 랑데뷰 지점으로 계속 이동.

```python
def _to_explore(self):
    self._cancel_goal()    # 반드시 첫 줄에
    self.state = 'EXPLORE'
    ...
```

### 논리 문제 A: 첫 번째 RENDEZVOUS 진입 불가

**원인:** 자율 트리거 조건에 `self.next_rv_point is not None` 체크가 있는데,  
최초 `__init__`에서 `next_rv_point = None`으로 초기화되어 있음.

**수정:** `__init__` 초기화 (line 134 근처)
```python
self.next_rv_point = (0.0, 0.0)   # None → 원점 bootstrap
```

첫 랑데뷰는 원점(0,0) 근처에서 만남. 이후 전체 만남 시 실제 좌표로 갱신됨.

### 논리 문제 B: `received_maps` 사이클 간 미클리어

**원인:** `received_maps`에 이전 랑데뷰 사이클 데이터가 남아 K-means 입력 맵이 오염됨.

**수정:** `_enter_rendezvous()` 진입 시 초기화
```python
def _enter_rendezvous(self):
    if self.state != 'EXPLORE':
        return
    self.received_maps = {}    # 추가
    ...
```

---

## 제거 대상 코드 목록

### robot_agent_node.py

| 종류 | 이름 | 이유 |
|---|---|---|
| 상수 | `MERGE_COOLDOWN` | 더 이상 사용하지 않음 |
| 상수 | `RENDEZVOUS_TIMEOUT` | retry 로직 제거 |
| 상수 | `RV_MAX_RETRY` | retry 로직 제거 |
| 인스턴스 변수 | `self.last_merge_time` | `MERGE_COOLDOWN` 제거와 함께 |
| 인스턴스 변수 | `self._rv_retry_count` | retry 로직 제거 |
| RENDEZVOUS tick | line 593-658 (분기 본문, retry 포함) | 도착 감지(597-604) 보존하며 재작성 |

### coordinator_node.py

| 종류 | 이름 | 이유 |
|---|---|---|
| Publisher | `rv_pub` | RENDEZVOUS broadcast 제거 |
| 변수 | `last_rv_time` | RENDEZVOUS broadcast 제거 |
| 타이머 | 120초 주기 RENDEZVOUS 발행 | 각 로봇이 자율 판단 |

---

## 수정 범위 요약

| 문제 | 파일 | 변경 성격 |
|---|---|---|
| 1 | robot_agent_node.py (`_publish_shared_map`, `_received_shared_map_cb`, `_do_merge`) | RENDEZVOUS 상태 가드 추가 |
| 2+4 | robot_agent_node.py (전반) | `_enter_rendezvous()`, `_to_explore()` 신규, RENDEZVOUS tick 재작성 |
| 3+5 | robot_agent_node.py (`_run_kmeans_and_assign`, `_kmeans_assignment_cb`, `__init__`) | 부분 만남 처리, rv_point 정책 |
| 버그 1 | robot_agent_node.py (`_run_kmeans_and_assign`) | dict 갱신 방식 수정 |
| 버그 2 | robot_agent_node.py (`_to_explore`) | `_cancel_goal()` 추가 |
| 문제 A | robot_agent_node.py (`__init__`) | `next_rv_point` bootstrap |
| 문제 B | robot_agent_node.py (`_enter_rendezvous`) | `received_maps` 클리어 |
| 보조 | coordinator_node.py | RENDEZVOUS broadcast 제거 |

---

## 검증 방법

```bash
# 1. 시뮬레이션 실행
docker compose up -d
ros2 launch multi_explorer multi_explore_decentralized.launch.py

# 2. 문제 1 확인: EXPLORE 중 맵 교환 없음
ros2 topic echo /tb3_0/shared_map   # EXPLORE 중 메시지 없어야 함

# 3. 문제 2+4 확인: 자율 RENDEZVOUS 진입
ros2 topic echo /tb3_0/agent_state  # 120초 후 RENDEZVOUS 전이 확인

# 4. 문제 3+5 확인: K-means 결과
ros2 topic echo /kmeans_assignment --once   # zones 내용, next_rv 포함 여부

# 5. 부분 만남 시 C의 zone 유지 확인
# tb3_2(C)가 랑데뷰 불참 시 → tb3_0, tb3_1의 zone이 C zone 침범 안 해야 함
```
