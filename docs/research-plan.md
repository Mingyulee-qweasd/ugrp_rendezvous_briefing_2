# Research Plan

본 연구의 framing, RQ, ablation, phase 로드맵, 평가 지표, 위험을 정리한다. 운영 invariant 는 `CLAUDE.md`, 코드 구조는 `docs/architecture.md`, 식 매핑은 `docs/paper-notes.md` 참조.

---

## §1. 연구 한 줄 요약 + RQ anchoring

**한 줄:** 통신 단절 (intermittent connectivity) 환경에서 멀티로봇이 만나는 랑데부 시점에 한 번 호출되는 **VLM 기반 semantic task allocation** 모듈을 설계하고, 거리·시간 weighted-sum baseline 대비 의미적·이질적 task 분배에서 우월성과 한계를 측정한다.

**시나리오:** 건물 화재 재난 대응 / 실내 군사 정찰. 미지 실내를 통신 단절 상태로 분담 탐사하면서 의미적으로 이질적인 task (화재 진원, 부상자·인질, 위험물, 적 위치 등) 를 발견·할당한다. 본 UGRP 는 simulation 한정.

**Research Questions:**

- **RQ1.** 의미적·이질적 task allocation 에서 VLM 의미 추론이 `α·exploration + β·task completion` weighted-sum baseline 보다 (특히 의미 우선순위·역량 적합 측면에서) 우월한가.
- **RQ2.** 입력을 점진적으로 늘릴 때 (prompt-only → +map → +sensor) VLM 할당 성능이 어떻게 변하는가. 입력 추가가 항상 개선이라는 보장은 없다 (COMRES-VLM 의 frontier 추가가 search 를 악화시킨 paper claim 참고).
- **RQ4.** capability hard-filter + 2-단 fallback (VLM → weighted-sum → frontier) 이 hallucination 과 infeasible assignment 를 실용 임계 이하로 막는가.

**De-scoped — RQ3 (랑데부 지점을 VLM 으로 추천):** 본 UGRP 범위 아님. `RendezvousManager` / `FrontierDetector` / SLAM / Nav2 / `MapMerger` 는 stack 으로 고정하고 VLM 화 대상에서 제외. RQ3 를 본 연구에 포함하면 stack 안정성·VLM allocator 평가가 동시에 흔들려 두 기여가 entangle 된다. allocation 단일 축에 집중하여 비교 가능성을 확보한다.

**왜 이 4개 (3개 active + 1개 de-scoped) 인가.** RQ1 은 본 연구의 핵심 claim 축. RQ2 는 입력 modality 의 marginal contribution 을 분해. RQ4 는 산업적 사용 가능성 (안전 보강 메커니즘) 을 검증. RQ3 는 본 연구의 시간·연산 자원을 고려할 때 별도 후속 과제로 분리하는 편이 낫다.

---

## §2. 왜 task allocation 인가 — 횡단 disambiguate

본 연구가 다루는 자원 배분 결정은 **task allocation 하나**다. 나머지 stack (SLAM, Nav2, frontier 검출, map merge, rendezvous 지점 계산) 은 정확하게 동작한다고 전제하고 입력으로 받아쓴다. stack 의 "정확함" 의 정의는 `docs/module-contracts.md §1-§8` 에 있다.

코드의 `core/task_allocator.py:11-33` 과 `nodes/task_manager_node.py:17-21` 는 IROS 2022 식(12) 의 task = `(좌표, duration)` 튜플 용 자리로 비워둔 stub 이다. 현재 모든 분배는 `core/exploration_planner.py:139 assign_targets()` 가 frontier 기반 area coverage 로 처리한다 — 이건 미탐사 영역을 효율적으로 나누기 위한 할당이지 의미적 task 할당이 아니다.

본 연구의 task `ω_j` 는 **semantic** 이다: 화재, 부상자, 인질, 위험물, 적 위치 등. `(좌표, duration)` 튜플로 환원하면 화재와 단순 미탐사 frontier 가 같은 객체가 되며 의미 차이가 소멸한다. 따라서 본 연구의 task allocation 은 코드의 현재 `task` 변수보다 한 단계 확장된 개념이며, **frontier 할당 ≠ semantic task 할당** 이다.

이 disambiguate 가 세 군데에 일관 적용되어야 한다 (cross-read 항목): 본 §2, `docs/paper-notes.md §1.7` (식(12)의 task 가 좌표·duration 튜플임을 명시), `docs/module-contracts.md §9` (코드 `task_allocator.py` 변수의 의미가 본 연구 semantic task `ω_j` 로 어떻게 확장되는지). 세 곳이 어긋나면 후속 코드 작성자가 "frontier 잘 잡으면 task allocation 해결된 것 아닌가" 라는 잘못된 결론으로 이끌린다.

---

## §3. IROS 2022 한계 (sharpened)

베이스 논문 (Bramblett, Peddi, Bezzo, IROS 2022 — 본 저장소의 frontier · rendezvous · weighted-sum allocation 의 출처) 의 한계를 본 연구 framing 기준으로 정리한다.

- **(i) 거리·시간 metric only.** Objective 는 식(12) 의 `α·exploration_term + β·task_completion_term`. 두 항 모두 결국 거리·시간 단위. 의미적 우선순위 (예: "인명구조 > 위험물 봉쇄") 는 들어갈 자리가 없다.
- **(ii) 로봇 이질성 부재.** 모든 로봇이 동일 TB3 burger 가정. battery 잔량, sensor suite, max speed, 누적 coverage 같은 이질 상태를 objective 가 받지 않는다.
- **(iii) task = (좌표, duration) 튜플로만 표현 → 의미 소멸.** 화재 진원과 단순 미탐사 frontier 가 같은 자료형이 되며, α/β 두 스칼라로는 둘의 차이를 복원할 수 없다.
- **(iv) α·β scalarization → 시나리오 의존적 수동 재튜닝.** 화재 vs 정찰 vs 일반 탐사마다 α/β 를 사람이 다시 튜닝해야 한다.
- **(+) 미복귀 로봇 처리 단순.** 통신 끊긴 로봇의 상태는 last-known + 단순 추정으로 대체. 이질 로봇이면 더 큰 정보 손실.

**Framing 주의 (한 단락).** 위 한계는 "weighted-sum 의 optimization 이 부정확하다" 가 아니라 "**objective 모델이 빈약하다**" 는 결론으로 적어야 한다. 식(12) 의 solver 는 자기 objective 에 대해 잘 최적화한다. 문제는 그 objective 가 의미·이질성·시나리오 의존성을 두 스칼라 (α, β) 로 압축하면서 표현력을 잃는다는 것이다. "VLM 도 무언가를 최적화한다" 는 가상의 리뷰어 반박은 이 framing 으로 회피된다.

**비교 가능성 보장.** 본 연구의 weighted-sum baseline (식(12) 포팅) 은 IROS 2022 의 원안을 그대로 따라 α, β 를 시나리오 평균으로 grid search 한다. baseline 의 α/β 를 본 연구에 유리하게 튜닝하지 않도록 (즉 baseline 을 일부러 약하게 만들지 않도록) grid search 절차와 채택값을 결과 보고에 명시한다. 그렇지 않으면 RQ1 의 비교가 baseline 약화에 의한 인공물로 의심된다.

---

## §4. VLM 도입 가설

**가설.** 시나리오·정책·이질 로봇 상태·semantic task 라벨을 자연어·시각 입력으로 함께 받는 VLM 은, α/β 로 압축되지 않는 의미·역량 신호를 그대로 잡아 weighted-sum 보다 의미 우선순위·역량 적합에 강한 할당을 낼 수 있다.

**입력.**

- `M_t` — 랑데부 시점의 merged 관측 union 맵 이미지 (`merged_map`). 안 가본 영역은 unknown(-1) 으로 남는다. ground-truth 전체 맵 사용 금지 (CLAUDE invariant).
- `{s_i}` — 로봇 상태 프롬프트 (텍스트). 위치, battery, capability set, max speed, 누적 coverage.
- (옵션) task 지점 onboard RGB — `+sensor` ablation 에서만 추가.
- `π` — 자연어 high-level policy ("인명구조 최우선" 등) 런타임 주입 가능.

**출력.** open-vocabulary semantic task → 이질 로봇 할당 `Ψ`. JSON `{robot_id: task_id_or_None}`.

**호출 시점.** 랑데부 시점 서버측 1회 호출. 평시 로봇 노드는 자율 동작하며 VLM 호출 비용을 부담하지 않는다 (overhead 0).

**hard-filter + 2-단 fallback.** capability·battery 미달 (robot, task) 쌍은 사전 차단. VLM API timeout / 검증 실패 시 식(12) weighted-sum 할당으로 회귀. 그것도 실패하면 `assign_targets()` frontier 할당 (마지막 보루, 의미 손실 감수). 자세한 계약은 `docs/module-contracts.md §9`.

**TBD — 미결 결정 (명시).**

- `R_j` (task j 의 필요 역량). 두 가지 선택지: (a) 명시 입력으로 prompt 에 미리 박는다, (b) VLM 이 task label 에서 추론. 결정 보류.
- `u_j*` (task j 의 ground-truth 긴급도 rubric). 시나리오별 사전 정의 방식 결정 보류.

**TBD 미고정 시 위험.** `u_j*` rubric 을 VLM 프롬프트와 독립적으로 사전 고정하지 않으면 평가가 순환 논증이 된다 — VLM 출력이 ground-truth 우선순위를 정의해 버리면 VLM 은 자기 자신과 비교하게 된다. §8 위험 항목 참조.

**입력 modality 별 sub-hypothesis (RQ2 분해).**

- **H_prompt (prompt only).** 텍스트 형태의 task label 과 robot capability 만으로도 VLM 은 weighted-sum 이 표현하지 못하는 의미 우선순위 (예: "victim" > "obstacle") 를 할당에 반영한다. 가장 보수적 가설 — `+map` / `+sensor` 가 없어도 의미 추론의 순효과가 잡혀야 한다.
- **H_map (prompt + M_t).** 공간 맥락 — 방 연결성, frontier 분포, robot 들이 어디 흩어져 있는지 — 이 추가되면 의미 우선순위와 거리·도달 가능성을 함께 고려해 H_prompt 보다 `J_pw` 가 개선된다. 단, 맵 이미지가 흐릿할 때 (관측 union 의 빈 영역이 클 때) 오히려 hallucination 위험.
- **H_sensor (prompt + map + sensor).** task 지점의 onboard RGB 가 ambiguous text label (예: "flame" vs "smoke") 의 실제 시급도를 시각으로 확인해 우선순위를 보정한다. **반례 가능성:** 카메라 노이즈·낮은 조도가 시각 hallucination 을 유발하면 오히려 H_map 보다 악화될 수 있다. COMRES-VLM 의 frontier 추가가 search 를 악화시킨 paper claim 과 같은 구조의 finding 가능.

세 sub-hypothesis 는 각각 5-arm 의 marginal 비교 (prompt-only vs +map, +map vs +map+sensor) 로 검증한다. arm 간 차이가 통계적으로 유의하지 않을 가능성도 finding 으로 보고.

---

## §5. Phase 로드맵

**Phase 1 — stack 안정화 (현재 단계).**

- 식(6) 기반 frontier 분배 + K-means 영역 할당이 동작 중 (`exploration_planner.py:139`, 상수 `DELTA = 8.0`, `VISITED_RADIUS = 0.8` 은 `exploration_planner.py:21-22`).
- 목표: 95% coverage 평균 5분 이내 (homogeneous TB3, 단일 sim 환경).
- 출구 조건: stack-health gate (§6) 모두 통과.

**Phase 2 — semantic task & 이질성을 sim 에 도입.**

- **로봇 이질성.** battery 잔량, sensor suite, max speed 를 sim model 에 추가하고 `/{ns}/agent_state` 메시지를 확장 (현재는 FSM string only — `robot_agent_node.py:398-402`).
- **semantic task object.** 화재 (visual prop), victim, 위험물 등을 Gazebo world 에 배치. task 검출 경로 (vision 기반) 와 메시지 타입 신규 정의.
- **`+sensor` ablation 용 카메라.** TB3 burger 는 카메라 기본 미탑재 — Gazebo plugin 추가 필요.
- Phase 2 산출물 없이 Phase 4-5 비교는 의미가 없다 (이질성이 없으면 RQ1 의 "역량 적합" 측정 불가).

**Phase 3 — weighted-sum baseline 구현.**

- 식(12) MATLAB `allocateTasks.m` (`reference_code/` 참조) 를 Python 포팅 → `core/task_allocator.py` 채움.
- α, β 는 시나리오별로 grid search 또는 저자 권장값에서 출발. 어떤 α, β 를 baseline 으로 채택했는지 결과에 명시.
- `nodes/task_manager_node.py:17-21` 의 logger only skeleton 에 ROS subscribe / publish 추가.

**Phase 4 — VLM allocator 구현.**

- 3-layer 호출 패턴 (ROSClaw 참고): (i) 빠른 capability hard-filter, (ii) VLM 호출 (이미지+텍스트), (iii) 출력 파싱/검증.
- 호출 시점은 랑데부 시점 1회 (서버측). robot 측은 결과만 받는다.
- 2-단 fallback 강제: VLM timeout → weighted-sum → frontier.
- GPT-4o snapshot 고정 (예: `gpt-4o-2024-08-06`) + temperature·seed 고정 권장. 비결정성 잔여는 분산 보고.

**Phase 5 — 5-arm ablation 평가.**

| Arm | 입력 | 역할 |
|---|---|---|
| Random | 무작위 permutation | Floor — 성능 하한 (baseline 아님) |
| Weighted-sum | 거리·시간 metric (α, β) | 주 baseline — IROS 2022 식(12) 포팅 |
| Ours — prompt only | 로봇 상태 텍스트 + task 텍스트 | VLM 의미 추론의 순효과 |
| Ours — prompt + map | + `M_t` 이미지 | 공간 맥락의 기여 |
| Ours — prompt + map + sensor | + task 지점 onboard RGB | 시각 semantic perception 기여 |

같은 시나리오·맵·spawn·random seed 위에서 5 arm 을 N 회 반복. arm 별 §6 의 연구 지표를 보고.

**Phase 별 acceptance criterion (실험 절차를 자기 검증 가능하게).**

| Phase | 출구 조건 | 미달 시 |
|---|---|---|
| Phase 1 | 95% coverage 평균 ≤ 5분 · stack-health gate 4항목 모두 통과 · 5 seed 분산 보고 | 다음 phase 진행 금지. stack 결함부터 디버그 |
| Phase 2 | `/{ns}/agent_state` 가 `{battery, capability, max_speed, coverage}` 필드 publish · Gazebo world 에 fire/victim/hazard prop ≥3 종류 배치 · `+sensor` arm 용 카메라 RGB `/camera/{ns}/image_raw` publish | Phase 3-5 baseline 비교 의미 없음 (이질성·semantic task 없이는 RQ1 측정 불가) |
| Phase 3 | weighted-sum baseline 이 random arm 대비 `J_pw` ≥ 30% 우월 · α/β grid search 채택값 명시 · `task_allocator.allocate()` 가 deterministic 출력 | baseline 약화 가능성, α/β 재튜닝 또는 식(12) 포팅 오류 점검 |
| Phase 4 | VLM allocator hallucination rate < 5% · fallback rate < 20% · GPT-4o snapshot 명시 | hard-filter 보강 또는 prompt 재설계. VLM 호출 단계 fallback 미작동 시 안전성 문제 |
| Phase 5 | 5-arm × 30 seed × ≥ 3 시나리오 반복 · paired test 로 RQ1·RQ2·RQ4 답 정량화 · 분산·통계 검정 결과 보고 | 표본 부족이면 시나리오·seed 추가, framing 변경 금지 |

acceptance criterion 미달 시 다음 phase 진행 금지 — 미달인 채로 진행하면 후속 결과의 원인 규명이 불가능해진다.

---

## §6. 평가 지표 (2 그룹 분리)

**Group A — Stack-health gate** (스택이 동작한다는 증명용. **본 연구의 평가 지표 아님.**)

- coverage 시간 함수 `c(t)`
- 95% coverage 도달 시간
- 중복 할당 횟수 = 0 (`exploration_planner.py:169` 의 `assigned_keys` invariant)
- rendezvous 성공률 (timeout 30s 내 — `RENDEZVOUS_TIMEOUT` = 30.0, `robot_agent_node.py:42`)

Stack-health gate 는 Phase 1 출구 조건이며, Phase 3-5 비교에서 arm 간 성능 차이가 stack 결함이 아닌 allocation 차이에서 왔다는 것을 보증하는 prerequisite.

**Group B — 연구 지표** (allocation 평가용)

- **`J_pw`** — priority-weighted completion time. `Σ_j w(ℓ_j, π) · t_complete(j)`. 시나리오별 ground-truth 우선순위 `w` 를 §4 의 TBD 결정에 따라 사전 고정.
- **긴급 task first-response time** — 최고 우선순위 task 가 발견된 시점부터 첫 로봇이 도착하기까지의 시간.
- **capability-match rate** — 할당된 (robot, task) 쌍 중 robot 의 capability set 이 task 의 필요 역량을 만족하는 비율.
- **hallucination rate** — VLM 이 존재하지 않는 task 를 생성한 비율.
- **infeasible-assignment rate** — capability 또는 battery 미달인 (robot, task) 쌍이 출력에 포함된 비율 (hard-filter 가 잡지 못한 잔여분).
- **fallback rate** — 전체 호출 중 weighted-sum / frontier 로 회귀한 비율.
- **VLM API latency / 호출 비용 / 분산** — 호출당 평균·중앙값·95p latency, USD 비용, 같은 입력 반복 시 출력 분산 (GPT-4o 비결정성 측정).

`J_pw` 와 capability-match rate 가 RQ1 의 주 지표, hallucination rate / infeasible-assignment rate / fallback rate 가 RQ4 의 주 지표. RQ2 는 5-arm 의 `J_pw` 추이로 답한다.

**`J_pw` 수식과 단위.**

```
J_pw = Σ_j  w(ℓ_j, π) · t_complete(j) / Σ_j w(ℓ_j, π)
```

- `t_complete(j)` — task j 가 발견된 시점부터 할당된 robot 이 task 위치 (xy_goal_tolerance = 0.25m, `nav2_tb3_*.yaml`) 에 도달할 때까지의 시간 [sec]. 미완료 task 는 시나리오 timeout 으로 censor.
- `w(ℓ_j, π) ∈ [0, 1]` — task label `ℓ_j` 와 정책 `π` 가 부여하는 정규화 우선순위. §4 의 `u_j*` rubric 으로 사전 정의 (VLM 출력과 독립).
- 분모는 가중치 합. 같은 시나리오 안에서 task 수가 달라도 arm 간 비교 가능.

낮을수록 좋다. `J_pw` 단독으로는 "긴급 task 가 먼저 처리됐는가" 만 잡으니 capability-match rate 와 함께 보고.

**통계 검정 단위.**

- 같은 시나리오·맵·spawn pose 위에서 random seed 만 바꿔 N=30 회 (권장 하한) 반복.
- arm 간 비교는 **paired Wilcoxon signed-rank test** (정규성 가정 없음. seed 가 같으면 random·weighted-sum·VLM 모두 같은 random task 배치를 본다는 pairing 활용).
- 유의 수준 α = 0.05, Bonferroni correction (5 arm × 3 sub-hypothesis = 15 비교).
- effect size 도 함께 보고 (Cliff's δ 권장 — 비모수, 해석 직관적).

표본 수와 검정 방식을 **결과 보고 전에 사전 등록** 한다 (post-hoc data peeking 회피). pre-registration 위반은 §8 R1 의 순환 논증 위험과 결합되면 framing 전체 신뢰성에 영향.

---

## §7. Stub vs Real 현황 표

작성 시점 기준 코드 상태.

| 모듈 | 상태 | 위치 |
|---|---|---|
| `TaskAllocator.allocate()` | **STUB** (`return {}`) | `core/task_allocator.py:11-33` |
| `TaskManagerNode` | **STUB** (logger only) | `nodes/task_manager_node.py:17-21` |
| `ExplorationPlanner.assign_targets()` | **REAL** — 현재 fallback (frontier) | `core/exploration_planner.py:139` |
| K-means 영역 분할 + auction | REAL | `exploration_planner.py kmeans_partition` |
| `FrontierDetector` | REAL | `perception/frontier_detector.py` |
| `MapMerger` | REAL | `perception/map_merger.py` |
| `RendezvousManager` | REAL | `core/rendezvous_manager.py` |
| FSM (`INIT_SCAN → EXPLORE → RENDEZVOUS`) | REAL | `nodes/robot_agent_node.py:398-410` |
| Spawn poses | REAL | `robot_agent_node.py:46-50` |
| 통신 상수 (`COMM_RANGE` 등) | REAL | `robot_agent_node.py:38-43` |
| 외부 stack — slam_toolbox (async, res 0.05) | external | launch 설정 |
| 외부 stack — Nav2 (DWB controller) | external | launch 설정 |
| **신규 — semantic task 메시지 타입** | **TBD (Phase 2)** | — |
| **신규 — `/{ns}/agent_state` 확장 (battery/capability)** | **TBD (Phase 2)** | — |
| **신규 — Gazebo 카메라 플러그인** | **TBD (Phase 2)** | — |
| **신규 — VLM allocator (3-layer)** | **TBD (Phase 4)** | — |

자세한 계약은 `docs/module-contracts.md`. 식 매핑은 `docs/paper-notes.md §7`.

---

## §8. 위험

**(R1) 순환 논증.** `u_j*` rubric 을 VLM 프롬프트와 독립적으로 사전 고정하지 않으면, ground-truth 우선순위가 VLM 출력에 의존하게 되어 VLM 이 자기 자신과 비교하는 셈이 된다. **완화:** 시나리오별 우선순위 rubric 을 VLM 호출 전에 외부 문서로 고정, 평가 시점에 변경 금지.

**(R2) 시나리오 다양성 부족 → 프롬프트 패턴 overfit.** 시나리오·맵·task 분포가 좁으면 VLM 이 "의미 추론" 이 아니라 "프롬프트 표면 패턴" 을 외운다 — "진짜 추론 vs 외운 패턴" 을 구분할 수 없게 된다. **완화:** 맵·로봇 구성·task 라벨·우선순위 정책 `π` 를 randomize, held-out 시나리오 분리.

**(R3) Phase 2 미완.** 이질 로봇·semantic task 가 아직 sim 에 없다. Phase 2 가 끝나기 전에는 RQ1 의 "역량 적합" 측정 자체가 불가. **완화:** Phase 2 산출물 (sensor plugin, battery model, semantic prop) 을 명시적 마일스톤으로 분리.

**(R4) VLM 비결정성 + 모델 업데이트.** GPT-4o 는 같은 입력에도 출력이 흔들리고 ("non-determinism" 은 paper claim 라벨 — Anthropic·OpenAI 공식 입장 확인 필요), API 단계에서 모델 버전이 바뀐다. **완화:** snapshot 모델명 고정, temperature·seed 고정, 같은 입력 N 회 반복하여 분산 보고. 평가 기간 동안 모델명 freeze.

**(R5) sim-to-real 격차.** 본 UGRP 는 simulation 한정. 실제 화재 현장·실내 정찰의 noisy perception, 통신 packet loss, 로봇 고장은 평가에 포함되지 않는다. **완화:** 본 연구의 claim 을 "sim 환경 한정" 으로 명시. real-robot 확장은 후속 과제.

**(R6) VLM API timeout / network 단절.** 폐쇄형 API 는 latency 보장이 없다 — "VLM API latency < 3s 보장" 같은 invariant 를 쓰지 말 것. **완화:** 2-단 fallback (VLM → weighted-sum → frontier) 을 강제, robot 측은 VLM 응답이 없어도 자율 동작 가능해야 한다 (CLAUDE invariant: VLM 은 서버측 1회, robot overhead 0). fallback rate 를 §6 지표로 보고.

**(R7) 베이스 논문 ↔ COMRES-VLM 혼동 + stack 출처 혼동.** IROS 2022 (Bramblett 외) 는 본 stack 의 **frontier·exploration·rendezvous·weighted-sum task allocation 로직 (식 (6)·(8)·(12))** 출처. SLAM (`slam_toolbox`)·Nav2 는 **표준 ROS2 패키지**로 IROS 2022 과 무관. MapMerger 는 custom 구현. 셋을 모두 "IROS 2022 reimplementation" 으로 묶어 적으면 표준 패키지를 논문 산출물로 잘못 attribute 하게 된다. COMRES-VLM (다른 논문) 은 ablation 점진 구조의 참고이며, 본 연구가 COMRES-VLM 의 가정 (상시 통신, 지속 waypoint 재계획) 을 따른다고 잘못 적으면 framing 전체가 무너진다. **완화:** `docs/paper-notes.md §1, §2` 의 가정 차이 표를 평가 보고서 도입부에 그대로 인용. COMRES-VLM 수치를 본 환경에서 본 것처럼 적지 말 것 — paper claim 라벨 필수.

**위험 ↔ RQ 매핑.**

| 위험 | 직접 영향 RQ | 완화 시점 |
|---|---|---|
| R1 순환 논증 (`u_j*` rubric) | RQ1·RQ2 (지표 정의 자체가 흔들림) | Phase 5 시작 전 rubric freeze |
| R2 시나리오 다양성 부족 → overfit | RQ1·RQ2 (외부 generalizability) | Phase 2 world 설계 단계 |
| R3 Phase 2 미완 | 전체 (RQ1 측정 자체 불가) | Phase 2 acceptance criterion 통과 |
| R4 GPT-4o 비결정성 | RQ4 (안정성·재현성) | Phase 4 — snapshot 고정 + 분산 보고 |
| R5 sim-to-real | claim 범위 (paper 결론부) | claim 을 sim 한정으로 명시 |
| R6 VLM API timeout | RQ4 (안전성) | Phase 4 — 2-단 fallback 강제 |
| R7 baseline 혼동 | framing 전체 신뢰성 | 글로벌 정책. 모든 문서가 1차 방어선 |

R1·R2 는 Phase 5 평가 결과의 의미 자체를 흔드므로 우선순위 최상. R3 는 phase 진행 자체를 막는다. R4·R6 는 RQ4 의 정량 보고 항목 (hallucination·fallback rate) 으로 자동 추적. R5·R7 은 보고서 framing 단계에서 통제.
