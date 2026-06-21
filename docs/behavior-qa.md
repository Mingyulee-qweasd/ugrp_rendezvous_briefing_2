# 시스템 동작·설계 Q&A

> 이 문서는 멀티로봇 탐사+task allocation 시스템의 **동작 방식·설계 의도**를 Q&A 형식으로
> 정리한 것이다. 코드를 직접 안 봐도 "왜 이렇게 동작하나"를 이해할 수 있게 쓴다. 새 질문·답변이
> 나올 때마다 이어서 갱신한다. 코드 사실 기준이며, 라인번호는 변할 수 있으니 함수명으로 찾을 것.
>
> **최종 갱신: 2026-06-21**
> 관련 문서: [architecture.md](architecture.md)(노드·토픽), [paper-notes.md](paper-notes.md)(식↔코드),
> 저장소 루트 `CLAUDE.md`(운영 invariant).

---

## 1. FSM (로봇 상태 기계)

로봇 1대(`nodes/robot_agent_node.py`)는 8개 상태를 가진다:
`INIT_SCAN, EXPLORE, RENDEZVOUS, WAIT_ALLOC, EXECUTE_TASK, PERFORM_TASK, DONE, DEAD`.

### 상태별 할당 시간 + 분기

| State | 할당 시간(상수) | 정상 완료 시 다음 | 임무 발견 시 | 그 외 분기 |
|---|---|---|---|---|
| **INIT_SCAN** | 8s | → RENDEZVOUS(부트스트랩) | 무시 | — |
| **RENDEZVOUS** | 최대 120s (`TRAVEL_WINDOW`); 전원 만나면 도착+5s 후 조기 진행 | → WAIT_ALLOC(만남≥2) / EXPLORE(혼자) | 무시 | 3회 연속 STUCK → 랑데부 포기 → EXPLORE |
| **WAIT_ALLOC** | 45s (`ALLOC_WAIT`) | 할당 수신 → EXECUTE_TASK / EXPLORE | 무시 | 45s 초과 → EXPLORE |
| **EXPLORE** | 40s (`RENDEZVOUS_PERIOD`; 정확히는 예약된 `next_rv_trigger_sec`까지) | 시간 경과 → RENDEZVOUS | **여기서만 분기!** 혼자가능→EXECUTE 즉시 / 불가→무시(탐사 계속) | STUCK→목표 blacklist 후 다른 frontier |
| **EXECUTE_TASK** | 예산 150s(`TASK_EXEC_BUDGET`); nav 무응답 60s(`TASK_NAV_TIMEOUT`)면 재발사 | 도착(1.0m `TASK_ARRIVE_DIST`) → PERFORM | 무시(이미 task 보유) | 예산/마감 초과 → 포기 → EXPLORE |
| **PERFORM_TASK** | **고정 아님** — 작업량 소진까지 | 완료 → EXPLORE | 무시 | 수행 중 마감 초과/동료 완료 → EXPLORE |
| **DONE** | terminal | — | 무시 | `/exploration_done` 수신 시 진입, 영구 정지 |
| **DEAD** | terminal | — | 무시 | 배터리 0 시 진입, 영구 정지 |

### 핵심: "임무 발견 시 분기"는 EXPLORE에서만
`_on_detect_cb` 첫 줄 `if self.state != 'EXPLORE' or self.my_task_id is not None: return`.
→ **탐사 중 + 빈손일 때만** 발견에 반응. 나머지 7개 상태에선 발견을 무시(중앙 할당기가 따로 처리).

### 가로지르는 타이밍
- STUCK 회복: navigating 중 15s 무이동(`STUCK_TIME`) → escape 4s(`ESCAPE_DURATION`) → 재경로.
- 주기 작업: 재계획 `PLAN_PERIOD=3s`, 맵 병합 `MERGE_PERIOD=2s`.

---

## 2. 임무 발견 시 로봇 행동 (식10)

발견은 `virtual_simulator._detect_tasks`가 로봇 LiDAR로 task를 "실제로 보면"(§5 참고)
`/{ns}/detected_tasks`로 발행. 로봇은 `_on_detect_cb`로 받는다.

- **EXPLORE + 빈손일 때만** 판단. `feasible_alone = (now + 이동시간 + base_duration ≤ deadline)`.
- **혼자 가능 → 즉시 처리**: `'claimed'` 발행(이중배정 차단) → EXPLORE 끊고 `EXECUTE_TASK` → 이동 → PERFORM → 완료.
- **혼자 불가 → 무시(탐사 계속)**: 상태 변화 없음. 예약된 랑데부 시각까지 계속 탐사 후 복귀.
  미룬 task는 중앙 할당기 `task_manager_node`가 별도 구독으로 갖고 있다가 **다음 랑데부서 식12로 배정**(coalition 가능).
- EXPLORE가 아니면(수행 중·랑데부 이동 중 등) 발견을 전부 무시 → 할당기 몫.

---

## 3. 랑데부 (Rendezvous)

### 주기: 초기만 짧음 (의도된 특례)
`_enter_rendezvous`: `period = RENDEZVOUS_PERIOD(40s) if initial else TRAVEL_WINDOW(120)+RENDEZVOUS_PERIOD(40)=160s`.
- **부트스트랩(초기)**: 40s 뒤 다음 랑데부. 스폰 직후 3대가 뭉쳐 있어 첫 랑데부는 이동 없이 즉시 성립 →
  맵 거의 모르는 상태로 초기 k-means/할당을 한 번 하고, **40s만 탐사 후 곧장 재조정**(정보가 좀 쌓였을 때).
- **이후 전부**: 160s 간격(= 약속 지점까지 되돌아오는 이동 120s + 탐사 40s).
- → "초기 k-means 후 몇십초 만에 재할당"은 버그가 아니라 이 40s 부트스트랩 윈도우.
- (참고: `RENDEZVOUS_PERIOD`는 coalition 데모용으로 100→40 단축된 값.)

### 동기화: loose sync + 대기창
- 모든 로봇이 **같은 약속 지점(`next_rv_point`)으로** 모인다(전체 만남 때 leader가 계산·broadcast).
- 각 로봇은 그 지점에서 **최대 120s 대기**(`TRAVEL_WINDOW`) → 먼저 온 로봇이 늦은 로봇을 기다린다.
- 시각 동기화는 느슨(loose). task 수행으로 한 로봇이 늦어지면 위상이 어긋날 수 있으나,
  **같은 장소 + 120s 대기창**이 오차를 흡수 → 오차가 120s 이내면 그대로 만난다.
- 오차가 크면(아주 긴 task) 그 로봇은 **혼자/부분 랑데부 후 다음 사이클에 재합류**. 남은 로봇들은
  **부분 만남(participants = 통신범위 내 로봇만)**으로 정상 진행 → 데드락·이중배정 없음.

### 수행 중 랑데부 시간이 오면?
**task가 우선 — 중단 안 함.** 랑데부 트리거는 EXPLORE 핸들러에서만 평가되므로,
EXECUTE/PERFORM 중엔 시각이 지나도 무시되고 task를 계속한다. task 완료(또는 예산/마감 포기) 후
EXPLORE 복귀 → 다음 tick에서 `now ≥ next_rv_trigger_sec`(이미 지남) → **즉시 RENDEZVOUS 진입**.

---

## 4. task 설정 / 데드라인

### 데드라인 모드: `from_discovery` (발견 후 시작)
- 마감 = **발견 시각 + `deadline_from_discovery`**. 발견 전엔 **마감 시계가 안 돈다**(시간 압박 0).
- (대안 `mission_start`: 절대 sim-time, 시작하자마자 시계가 돌아 미발견 task도 만료 가능 — 현재 아님.)
- **LiDAR 감지와 궁합**: 발견이 탐사 주도(늦어질 수 있음)인데, from_discovery라 늦게 발견돼도 마감이
  같이 밀려 **실패 안 함**. 그래서 5/5 달성에 핵심.

### 현재 5개 task (config/scenario_tasks.yaml)
| task | 위치 | 수행시간 | 마감(발견 후) | 역량 |
|---|---|---|---|---|
| 1 | (-5.80, -2.80) | 30 | +400s | A |
| 2 | (5.66, 2.45) | 25 | +400s | B |
| 3 | (-4.34, 3.75) | **250** | +230s | C |
| 4 | (6.30, -4.00) | 15 | +300s | A |
| 5 | (1.60, 4.40) | 10 | +400s | B |
- task3만 길어(250) **coalition 시연용**: 1대=250>230 불가 → defer → 랑데부서 2~3대 배정(지수 단축).
- `deadline_mission_start` 값들은 현재 모드에선 무시됨.

---

## 5. 탐사 (Frontier Exploration)

### 방식 (`_plan`, 3s 주기, EXPLORE에서만)
1. **frontier 검출은 병합맵(`merged_map`) 기준** — 자기 관측 ∪ 받은 맵.
2. **k-means zone으로 분업**: 자기 할당 zone 안 frontier 우선 선택(중복 회피). zone에 없으면 **전체 fallback**.
3. **식6 점수**로 최종 1개 선택: `F = ||f−x|| + Δ·||f−c_k||` (zone 밖 penalty Δ=8).

### 다른 로봇의 frontier도 갈 수 있나? → 그렇다
- frontier를 병합맵에서 뽑으므로, **맵을 합치면 남이 발견한 영역의 frontier도 알고 목적지로 설정 가능**.
- 평소엔 zone 분업이 먼저(같은 frontier로 안 몰리게), zone이 비면 전체(=남의 영역 포함)에서 가져온다.

### 통신 단절 framing
- 맵 공유는 **COMM_RANGE=3.0m 안일 때만**(`_received_shared_map_cb`) = 실질적으로 **랑데부에서** 합쳐진다.
- 떨어져 탐사 중엔 각자 *마지막 병합맵 + 자기 새 관측*으로만 frontier를 본다. 다음 랑데부서 갱신.

### 수행 중 탐사 여부
- **능동 frontier 탐색(`_plan`)은 EXPLORE에서만** → EXECUTE/PERFORM 중엔 새 frontier를 고르지 않음.
- 단 **지도 작성·병합(`_do_merge`)은 상시** → task로 이동하는 중에도 매핑·coverage는 늘고, 다른 task도
  발견될 수 있음. (PERFORM은 정지라 새 맵 거의 안 늘어남.)

---

## 6. 할당 목적함수 (식6/식12)

각 로봇은 **task 값 vs 탐사 값** 중 큰 쪽을 고른다(`core/task_allocator.py`).

```
task 값 = α·급박도 − β·완료시간          (α=8.0, β=0.5)
탐사 값 = γ·정보이득                      (γ=0.1)
```
각 항은 후보들 사이 **[0,1] min-max 정규화 후** 가중(동률이면 0.5).

### 각 항 정의·고정값
- **급박도(urgency)** = `1 / max(eps, deadline − now)` — 마감 임박할수록↑. `eps=1.0`(고정) 분모 하한.
- **완료시간(completion)** = `max(이동시간) + 수행시간`. 이동 = 거리/`max_speed(0.26)`. 수행 =
  `max(coalition_min, base × coalition_r^(n−1))`, `r=0.5·min=0.5`(고정). n대 coalition이면 지수 단축.
- **정보이득(info gain)** = **그 로봇이 보는 frontier 개수**(프록시). ⚠️ 논문은 탐사 엔트로피인데
  구현은 frontier 카운트로 단순화. 데이터 없거나 동률이면 0.5 fallback. → **후속 개선 포인트**.

### 가중치는 task에 치중 (데모용)
- `α 3→8`, `γ 0.5→0.1`로 튜닝(coalition 데모) → **feasible task가 있으면 거의 항상 task 우선**,
  탐사는 사실상 fallback. baseline은 더 균형(α=3, γ=0.5).
- LiDAR 감지에선 task 치중이 발견을 다소 늦출 수 있음(탐사 로봇↓) — 다만 task 다 끝나면 EXPLORE 복귀 +
  종료로직이 완주 강제로 보완. 균형을 원하면 γ↑/α↓.

---

## 7. STUCK: 원인과 해결

### 근본 원인: 시뮬레이터 점-충돌 ↔ Nav2 inflation 불일치
- **시뮬레이터**: 로봇을 **크기 없는 점**으로 보고, 다음 위치 셀이 벽이면 이동 전체 거부(`update()`).
  footprint·슬라이딩 없음 → 벽에서 2.5cm(반 셀)까지 붙어도 OK.
- **Nav2**: footprint 0.21m + `inflation_radius 0.15m` → 로봇 중심을 **벽서 ~0.15~0.25m 떨어뜨려** 계획.
- **불일치**: 같은 공간을 다르게 봄 → 벽 근처에서 (a) 목표가 벽밀착이면 Nav2가 경로 못 만듦, (b) 좁은 문은
  inflated 통로가 쪼그라들어 진동 → 15s간 0.3m 미만 이동 → STUCK.

### 해결 (목표를 벽에서 떨어뜨리는 전략 — 물리모델은 안 건드림)
- 부트스트랩 랑데부점 (0,0)→(0.25,0.4): (0,0)은 다른 맵(e7_1) 가정 잔재라 현재 맵선 벽 옆.
- `_validate_task_positions`에 0.25m clearance 경고: "free지만 벽밀착" 트랩 적발.
- `rendezvous_manager._snap_to_free`가 free+0.25m 여유 셀 우선.
- escape 강화(2→4s, 후진 0.24→0.72m) + 랑데부 3회 STUCK→탐사 복귀.
- task 위치 이동(task4 극단코너→6.30,-4.00, task5 벽밀착→1.60,4.40).

### 회복 시간: ~20초
15s 감지 대기(`STUCK_TIME`, Nav2 자체복구 먼저 기다림) + 4s escape + 재출발. **escape 자체는 4s지만,
"정지→재이동"까지 체감 ~20s.** 대부분의 잠깐 끼임은 Nav2가 15s 안에 풀어 STUCK 로그도 안 남음.

### 잔여 frontier 단계 STUCK은 왜? 더 고쳐야 하나?
- task 다 끝난 뒤 "98% 커버리지 채우기" 단계에서 발생. 원인 = **frontier가 벽·맵 경계에 생기므로**
  같은 점-충돌 mechanism(frontier 목표엔 clearance 미적용) + 일부 랑데부 뭉침(crowding).
- **전부 self-resolve**(STUCK = ESCAPE 완료 1:1), blacklist로 다른 frontier 선택 → 탐사 99% 완주·자동 종료.
- **더 고칠 필요 없음**: 임무 완료 후 + 자가 회복 + 종료 지장 없음. frontier는 "버려도 되는 목표"라
  task/랑데부처럼 clearance 강제가 절실하지 않음(강제하면 문 너머 미탐사 위험 = 회귀).
  굳이 한다면 hard-filter가 아니라 식6에 clearance **soft 선호 항** 추가가 정답에 가까움(현재 미적용).

### 근본 완화: 벽 슬라이딩 (적용됨, 효과 큼)
점-충돌의 "스치면 완전정지(hard-stop)" 부분을 직접 완화. `virtual_simulator.update()`에서 **대각 이동이
막히면 X축/Y축 단독 이동을 시도**(벽 따라 미끄러짐 — 실제 로봇처럼 접선 방향으론 계속 전진).
- **측정 효과**: 같은 설정(α8/γ0.1)에서 **STUCK 25→6회(~76%↓)**, 그리고 **task1 신뢰성 회복** —
  로봇이 좁은 문 옆에서 안 멈추고 미끄러져 들어가 방 진입·발견 → **안정적 5/5 자동종료(@t384)**.
- 배경: α/γ·STUCK_TIME 변경은 task1 미발견(4/5)의 원인이 *아니었음*(둘 다 4/5). **진짜 원인은 좌하단 방
  탐사가 ROS 비결정성+좁은문 frontier 제거로 ~50%만 됨** — 슬라이딩이 그 방 진입을 안정화해 해결.
- 한계: STUCK은 Nav2 본질상 0 불가(컨트롤러 진동 등 → escape가 받음). 인공원인(점충돌↔inflation)을
  *원천 제거*하려면 시뮬레이터에 footprint 충돌(Nav2와 일치)을 주는 게 정공법(미적용, 좁은문 정직하게 막힘).

---

## 8. 이번 세션 핵심 변경 요약 (2026-06-21)

LiDAR 실감지 전환 + STUCK 해결 → **데모 5/5 달성**(발견5·완료5·실패0·DEAD0, coverage 99.2%, 자동 종료).
- **감지**: omniscient 거리(6m, 벽 투시) → **LiDAR 실감지(4m + 시야차단 LOS, `_task_visible`)**.
- **STUCK**: §7 수정.
- **그 외 유지**: 발견 4초 재발행(시작 race), 배터리 비제약(drain 1.0→0.15, 0이면 DEAD 정지 방지).
- 전부 **미커밋**. 상세는 메모리 `project_ugrp_ren7.md` 및 플랜 `~/.claude/plans/4m-rosy-sky.md`.

---

## 변경 이력 (Changelog)
- **2026-06-21**: 최초 작성. §1 FSM, §2 발견 행동(식10), §3 랑데부, §4 task/마감, §5 탐사,
  §6 할당 목적함수, §7 STUCK, §8 세션 변경 요약.
- **2026-06-21 (이어서)**: §7에 "벽 슬라이딩" 추가 — STUCK 25→6회(~76%↓)+task1 신뢰성 회복으로
  안정적 5/5. α/γ·STUCK_TIME 실험(4/5 stall)은 원인 아니었고 좌하단 방 탐사 ~50% 변동이 진짜 원인이었음을 규명.
