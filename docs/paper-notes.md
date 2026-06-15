# Paper Notes — Background Literature ↔ Code Mapping

본 연구의 stack 중 **frontier·exploration·rendezvous·weighted-sum task allocation
로직 (식 (6)·(8)·(12))** 은 IROS 2022 (Bramblett·Peddi·Bezzo) 출처. **SLAM
(`slam_toolbox`) 과 Nav2** 는 표준 ROS2 패키지로 IROS 2022 과 무관. **MapMerger·
`virtual_simulator`** 는 custom 구현. VLM 모듈 설계는 COMRES-VLM (arXiv 2509.26324v3) 의
점진 ablation 구조와 ROSClaw (arXiv 2604.04664v1) 의 3-layer 아키텍처에서 패턴을
차용한다. 본 문서는 각 논문의 어떤 부분이 코드의 어디로 흘러갔는지, 그리고 본 연구가
**어디서 가설을 갈아끼웠는지** 를 한 곳에 정리한다.

본문 framing 의 1차 방어선은 §2 (COMRES-VLM). 베이스 논문 (IROS 2022) 과 COMRES-VLM
은 가정·호출 시점·할당 단위가 모두 다르며, 이 둘을 혼동하면 본 연구의 contribution
이 사라진다.

cross-doc: 식 ↔ 모듈 책임은 `module-contracts.md §6-§9`. 연구 의도·RQ 정의는
`research-plan.md`. 토픽 시그니처는 `api-reference.md`.

---

## §1. IROS 2022 — Bramblett, Peddi, Bezzo

> *"Coordinated Multi-Agent Exploration, Rendezvous, & Task Allocation in
> Unknown Environments with Limited Connectivity"*, IROS 2022.

### 1.1 Problem setting

- 통신 단절 (intermittent connectivity) 상태의 다중 로봇 팀.
- 미지 실내. 각 로봇은 LiDAR + odom + local SLAM 만 보유.
- 주기적 랑데부에서 맵 교환 + 영역 재분할.
- task 는 `(좌표, duration)` 튜플로 정의된 추상 task — 의미 차원 없음.

### 1.2 Key insight

영역 기반 (K-means + auction) 으로 탐사 책임을 나누고, 식 (6) 의 거리·영역 패널
티 결합 비용으로 frontier 를 선택. 랑데부 점은 식 (8) 의 가중 중심, 경로 정책은
식 `R_φ = min_φ φ(p_m + γ·n_unk) + (1-φ)p_k` 의 unknown 위험 가중치 `γ` 로 빠른
경로 / 안전 경로를 동적 선택.

### 1.3 Method modules

| 모듈 | 역할 | 코드 위치 |
|---|---|---|
| Frontier point selection | Sobel edge → 클러스터 중심 | `perception/frontier_detector.py:32-92` |
| K-means partition + auction | unknown 영역 분할 + 로봇 할당 | `core/exploration_planner.py:39-137` |
| Cost (6) frontier 할당 | `F_kp = ‖f_p − x_k‖ + Δ·‖f_p − c_k‖` | `core/exploration_planner.py:139-231` |
| Rendezvous decision | 가중 중심 + Moore 8-이웃 보정 | `core/rendezvous_manager.py:49-135` |
| Route policy (`R_φ`) | 빠른 길 vs 안전 길 | `core/rendezvous_manager.py:139-162` |
| FSM | `INIT_SCAN → EXPLORE → RENDEZVOUS` | `nodes/robot_agent_node.py:67, 397-410` |
| Task allocation (식 12) | priority 기반 weighted-sum | **현재 미구현** (`core/task_allocator.py:11-33` 스텁) |

### 1.4 식 (6) — Frontier cost

```
F_{k,p} = ‖f_p − x_k‖ + Δ · ‖f_p − c_k‖     (f_p ∉ ζ_k)
F_{k,p} = ‖f_p − x_k‖                          (f_p ∈ ζ_k)
```

- `x_k`: 로봇 k 의 현재 좌표.
- `c_k`: 로봇 k 에 할당된 클러스터 중심.
- `ζ_k`: 로봇 k 의 영역 셀 집합.
- `Δ`: 영역 밖 패널티 상수. 본 구현 `DELTA = 8.0` (`exploration_planner.py:21`).

코드의 `c_k` 는 `self.cluster_centers[robot_id]` (`exploration_planner.py:179`)
이며 K-means + auction 결과로 매 랑데부에서 갱신된다. `Δ` 가 크면 영역 외부
frontier 가 사실상 비활성화되어 책임 분리가 강해지지만, 영역이 비거나 부정확
할 때 회복이 늦어진다.

### 1.5 식 (7) — argmin

```
f_{k,p*} = argmin_p F_{k,p}
```

코드 매핑: `exploration_planner.py:182-225` 의 3-단 fallback loop. 1단은 식 (6)
+ visited (`VISITED_RADIUS=0.8`, `exploration_planner.py:22, 187`) + failed
blacklist 제외, 2단은 visited 무시, 3단은 모든 제약 풀고 최근접. `assigned_keys`
(`exploration_planner.py:169`) 가 같은 frontier 가 두 로봇에 동시 할당되지
않도록 막는다.

### 1.6 식 (8) — Rendezvous weighted centroid

```
x_r = argmin_r  Σ_j ‖ζ_j‖ · ‖x_r − c_j‖ / Σ_j ‖ζ_j‖
```

원 식은 L2 (또는 L1) 비용의 가중 평균 minimizer. 본 구현은 `Σ‖ζ_j‖·c_j / Σ‖ζ_j‖`
의 닫힌해 (`rendezvous_manager.py:83-86`) 를 사용 — 즉 L2² 비용의 정확 minimizer
이며 L2 비용의 근사. 실용 정확도는 충분하지만 식 (8) 의 엄밀한 해법이 필요한
비교에서는 명시 (`module-contracts.md §7` 도 같은 노트).

결과 셀이 occupied/unknown 이면 `_snap_to_free` (`rendezvous_manager.py:95-135`)
가 Moore 8-이웃 나선 탐색으로 가장 가까운 free 셀로 보정. `search_radius=20`
그리드 셀 내에 free 가 없으면 원본 좌표 그대로 반환.

### 1.7 식 (12) — Task allocation cost (본 연구의 baseline)

원 식 (논문 본문):
```
α(τ_e − q) Ψ_z(1)  −  β Σ_n  L_n / Ψ_z(n)  +  1
```

(`τ_e`: 임무 만기, `q`: 현재 시각, `L_n`: task duration, `Ψ_z`: 할당 함수)

- 첫 항 `α(τ_e − q)Ψ_z(1)`: 남은 시간에 대한 exploration 가중치.
- 둘째 항 `−β Σ_n L_n/Ψ_z(n)`: task completion 가중치 (소요시간 작을수록 이득).
- `α, β`: 시나리오마다 **사람이 사전 튜닝**해야 하는 스칼라.

**보강 노트 (본 연구의 framing 핵심):**

1. **본 연구의 contribution 은 식 (12) 의 solver 가 아니라 objective 를 대체** 하는 것.
   weighted-sum 자체를 푸는 알고리즘은 그대로 좋다. 우리는 `α·exploration + β·task`
   라는 **목적함수 모델** 을 의미·이질성·시나리오 의존성을 표현할 수 있는 latent
   (VLM 의 함수공간) 로 갈아끼운다.
2. ablation 의 **weighted-sum arm = 식 (12) 그대로 포팅** (`research-plan.md §5` 의
   Phase 3 산출물). 따라서 baseline 은 자기 objective 에 대해 optimal 이며, "VLM
   이 더 낫다" 는 측정 기준 자체를 새로 설계해야 한다 (`research-plan.md §6` 의
   `J_pw`, capability-match rate 등).
3. **식 (12) 의 task = `(좌표, duration)` 튜플** 이며 의미적 차원 (label `ℓ`,
   긴급도 `I`, 필요 역량 `μ_L`) 이 없다. 본 연구의 task `ω_j = (p_j, ℓ_j, I_j, μ_L^j)`
   와 다르다. 코드 `core/task_allocator.py:11-33` 의 `task` 변수명은 원 식 (12) 의
   튜플 자리지만, Phase 4 종료 시점에서는 본 연구의 semantic task 로 의미 확장된다
   (`module-contracts.md §9` 의 disambiguate 1줄, `research-plan.md §2` 참조).

> **금지 framing 재명시:** "optimization 이 부정확" 으로 적으면 리뷰어가 즉시
> "VLM 도 무언가를 최적화한다" 로 반박한다. 반드시 "objective 모델 빈약" 또는
> "weighted-sum scalarization 의 표현력 한계" 로 통일.

### 1.8 식 ↔ 코드 라인 매핑 표

| 정식화 | 코드 심볼 | 파일:라인 |
|---|---|---|
| `Δ = 8.0` (식 6 패널티) | `DELTA` | `exploration_planner.py:21` |
| `VISITED_RADIUS = 0.8` | `VISITED_RADIUS` | `exploration_planner.py:22` |
| `c_k = cluster_centers[k]` (식 6) | `self.cluster_centers[robot_id]` | `exploration_planner.py:179` |
| `ζ_k` (영역) | `self.cluster_zones[robot_id]`, `zone_cells` | `exploration_planner.py:37` |
| 식 (7) argmin loop | `assign_targets` 3-단 fallback | `exploration_planner.py:139-231` |
| `assigned_keys` (중복 차단) | `assigned_keys` | `exploration_planner.py:169` |
| 식 (8) 가중 중심 | `compute_rendezvous_point` | `rendezvous_manager.py:82-86` |
| `_snap_to_free` (Moore 8) | `_snap_to_free` | `rendezvous_manager.py:95-135` |
| `R_φ` 정책 | `select_route_policy` | `rendezvous_manager.py:139-162` |
| 식 (12) (현재 미구현) | `TaskAllocator.allocate()` 스텁 | `core/task_allocator.py:11-33` |
| FSM `INIT_SCAN → EXPLORE` | `_tick` | `robot_agent_node.py:397-405` |
| `RENDEZVOUS_TIMEOUT=30.0` | `RENDEZVOUS_TIMEOUT` | `robot_agent_node.py:42, 408` |
| `COMM_RANGE=3.0` | `COMM_RANGE` | `robot_agent_node.py:38, 319` |

### 1.9 한계 (sharpened 4-부 + 부가)

본 연구가 메우려는 IROS 2022 의 한계. 4 부분 모두 **objective 모델의 빈약함** 으로
귀속된다 (optimization 정확도가 아님).

1. **거리·시간 metric only**. 식 (12) 의 두 항은 (남은 시간) × (할당) 과 (소요
   시간) × (할당 역) 의 곱뿐 — 의미적 task 의 긴급도 `I` 와 label `ℓ` 를 담을 차원이
   부재.
2. **로봇 이질성 (battery, sensor suite, max speed, coverage) 을 objective 에 담을
   자리가 없음**. 단일 균질 팀 가정. 본 연구의 핵심 가정인 이질 팀에는 부적합.
3. **task = `(좌표, duration)` 으로만 표현 → 의미 소멸**. 화재 task 와 단순 미탐사
   frontier 가 같은 튜플로 환원되면 의미 차이가 `α/β` 스칼라로 복원 불가.
4. **`α·β` scalarization → 시나리오마다 사람의 수동 재튜닝**. 화재 vs 정찰
   시나리오 사이의 우선순위 차이를 weighted-sum 안에 자동 학습할 메커니즘 없음.

**부가 한계:** 미복귀 로봇 단순 추정 처리. 통신 끊긴 로봇의 last-known 상태를
"사라진 셈" 또는 "마지막 좌표에 정지" 로 처리하며, 본 연구의 `s_i^last` 는 이를
의미적 상태 (battery, capability, 마지막 시각) 까지 캐시하도록 확장.

---

## §2. COMRES-VLM (arXiv 2509.26324v3, 2026) — 강화

> *"COMRES-VLM: Coordinated Multi-Robot Exploration and Search with Vision-
> Language Models"*, arXiv 2509.26324v3, 2026 preprint.

본 §은 본 연구의 framing 1차 방어선이다. COMRES-VLM 을 베이스 논문 (IROS 2022)
과 혼동하면 본 연구의 contribution 이 사라지므로 가정·호출 시점·할당 단위 차이를
명시한다.

### 2.1 명시적 가정 차이 (중요)

| 항목 | COMRES-VLM | 본 연구 |
|---|---|---|
| **통신 가정** | 상시 통신 (서버-로봇 연결 유지) | **통신 단절** (intermittent, 랑데부에서만 연결) |
| **VLM 호출 시점** | 지속적 waypoint 재계획 (매 step 단위) | **랑데부 시점 1회** (서버측, robot overhead 0) |
| **할당 단위** | **waypoint allocation** ((좌표) 단위) | **semantic task allocation** (`ω_j = (p_j, ℓ_j, I_j, μ_L^j)`) |
| **검증자** | waypoint reachability (geometric) → <1% fallback | hard filter (capability/battery) + 2-단 fallback |
| **로봇 이질성** | 동질 팀 가정 | **이질 팀** (battery, sensor, speed 차이) |
| **자연어 policy** | 시나리오 prompt 위주 | 런타임 주입 가능 `π` ("인명구조 최우선" 등) |

> **베이스 논문과 혼동 금지.** 본 연구의 stack 중 IROS 2022 출처는 frontier·
> exploration·rendezvous·식 (12) 자리에 한정. SLAM/Nav2 는 표준 ROS2 패키지로 IROS
> 2022 과 무관. COMRES-VLM 은 비교 대상도 베이스도 아닌 **방법론 영감원**이다. 가정
> (상시 통신 vs 통신 단절) 이 다르므로 COMRES-VLM 의 결과를 본 연구의 baseline 으로
> 사용할 수 없다 — 비교는 식 (12) 의 weighted-sum 포팅과 한다.

### 2.2 Table III 점진 ablation (차용 패턴)

COMRES-VLM Table III 는 vision → +skeleton → +prior → +frontier 의 입력 점진
ablation 으로 각 입력의 한계 기여를 측정한다. 본 연구는 이 구조를 **task allocation
축으로 옮겨** 5-arm 으로 구성:

| Arm | 입력 | 역할 |
|---|---|---|
| Random | 무작위 permutation | Floor (성능 하한, baseline 아님) |
| Weighted-sum (식 12) | 거리·시간 metric (α, β) | 주 baseline |
| Ours — prompt only | 로봇 상태 + task 텍스트 | VLM 의미 추론의 순효과 |
| Ours — prompt + map | + `M_t` 이미지 | 공간 맥락 기여 |
| Ours — prompt + map + sensor | + task 지점 onboard RGB | 시각 semantic perception 기여 |

### 2.3 finding 가능성 — "입력 추가가 항상 좋지 않다"

COMRES-VLM Table III 에서 frontier 정보 추가가 search 성능을 **악화** 시켰다는
점은 그 자체로 finding 이며 본 연구도 같은 가능성을 인정한다. 즉 `+sensor` arm 이
prompt+map 보다 나쁠 수 있고, 이 경우 "VLM 의 시각 perception 이 본 시나리오에서
유용하지 않다" 라는 결론이 직접 contribution 으로 성립한다 (`research-plan.md §6`
의 평가 지표가 이를 측정).

### 2.4 차용한 / 차용하지 않은 부분

차용:
- 입력 점진 ablation 구조 (§2.2).
- VLM 출력에 대한 사후 검증 + fallback 패턴 — 단, geometric verifier 대신
  capability/battery hard filter (`module-contracts.md §9.3`).
- snapshot 고정 + 분산 보고로 reproducibility 다루기.

차용 안 함:
- 상시 통신 가정. 본 연구의 핵심은 **랑데부 시점 1회 호출**이며 이로써 robot
  측 연산 overhead 가 0.
- waypoint 단위 할당. 본 연구는 semantic task 단위.

---

## §3. ROSClaw (arXiv 2604.04664v1, 2026)

> *"ROSClaw: A Hierarchical Semantic-Physical Framework for ..."*, arXiv
> 2604.04664v1, 2026 preprint.

### 3.1 차용한 패턴 — 3-layer 아키텍처

| Layer | 역할 | 본 연구 매핑 |
|---|---|---|
| **Cognitive** | semantic 추론 (LLM/VLM) | VLM allocator (Phase 4) |
| **Coordination** | 다중 agent 조율 | `task_manager_node` + 랑데부 시점 hook |
| **Physical** | low-level 제어 | Nav2 + `slam_toolbox` (표준 ROS2 패키지) |

본 연구의 Phase 4 (VLM allocator) 가 cognitive layer 와 coordination layer 의
경계에 위치한다. cognitive 결과 (semantic 할당) 를 coordination layer 가 hard
filter + fallback 으로 검증한 뒤 physical layer 에 내려보낸다.

### 3.2 차용하지 않은 부분 — e-URDF physical guard

ROSClaw 는 e-URDF (extended URDF) 로 물리적 안전 제약을 layer 사이에 명시한다.
본 UGRP 는 sim 한정 + 단일 TB3 burger 모델이라 e-URDF 적용은 **보류**. sim-to-real
확장 시 재검토.

---

## §4. MATLAB 원본 (Bramblett et al. 공개 코드) ↔ Python 매핑

`reference_code/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments/`
에 있는 MATLAB 원본과 본 Python stack 의 매핑.

| MATLAB 원본 | Python 대응 | 비고 |
|---|---|---|
| `robotsMain.m` | `nodes/robot_agent_node.py` | ROS2 노드로 재구조. spawn 좌표는 `SPAWN_POSES` 로 외부화 (`robot_agent_node.py:46-50`) |
| `mainFSM_run.m` | `core/robot_state_machine.py` | 순수 FSM 만 분리. ROS 통신은 `robot_agent_node.py` |
| `frontierPoint.m` | `perception/frontier_detector.py` | Sobel + cv2 로 동일 동작 재현 |
| `rzDecide.m` | `core/rendezvous_manager.py` | 식 (8) + `R_φ` 정책 동일 |
| `allocateTasks.m` | `core/task_allocator.py` 의 **포팅 대상** | 현재 스텁. Phase 3 weighted-sum arm 의 직접 출처 |
| `TaskAllocation_DS.m` | `nodes/task_manager_node.py` | 데이터 구조 정의부. 현재 스켈레톤만 |
| `generateTask.m` | (sim 환경, Phase 2) | task spawn 로직. 본 연구는 Gazebo world 와 detection 경로로 대체 |
| `taskChecker.m` | (TBD, 평가 스크립트) | task 완료 판정. 평가 지표 `J_pw` 측정에서 재사용 |
| `conflict_avoidance.m` | `core/conflict_resolver.py` | 경로 충돌 회피 |

`allocateTasks.m` 의 식 (12) 가 Phase 3 weighted-sum baseline 의 **유일한 정답** 인 점이
중요하다. 즉 baseline arm 은 매트랩에서 검증된 비용 함수를 그대로 Python 포팅
하므로 baseline 자체에 대한 신뢰는 baseline 의 구현 충실도로 환원된다.

---

## §5. Jazzy-Multi-Robot-Sandbox (참고만)

ROS2 Jazzy 기반 멀티로봇 샌드박스. **본 UGRP 는 ROS2 Humble** 이라 패키지 호환성
없음. 본 연구에서는 다음만 패턴 참고:

- launch 파일 구조 (다중 네임스페이스 spawn).
- TF 트리 디버깅 절차.

직접 가져온 코드 없음. 본 stack 의 launch 파일은 `ugrp_ws1/ros2_ws/src/multi_explorer/launch/`
에 독립적으로 작성되어 있다.

---

## §6. 원문 vs 우리 해석 구분 노트

본 문서의 모든 인용은 다음 규칙을 따른다. 글로벌 정책 (`~/.claude/CLAUDE.md §4`)
의 fact-grounding 원칙 재명시:

- 식 번호 (`(6), (7), (8), (12)`) 는 IROS 2022 본문 표기 그대로.
- 코드 라인 인용은 `file:line` 형식 (예: `exploration_planner.py:21`).
- 원문 수치와 본 구현 수치를 섞어 적지 않는다. 예: 식 (8) 의 정확 minimizer 와
  본 구현의 L2² 가중 평균이 다르다는 점을 §1.6 에서 명시.
- "본 연구는…" 으로 시작하면 우리 해석 / 결정. "원문은…" 으로 시작하면 논문 본문.
- COMRES-VLM Table III 의 finding 인용 시 표 번호 명시. 본 §2 의 5-arm 은 우리가
  옮긴 구조이며 원문 동일 표가 아님.

---

## §7. Paper formulation ↔ Code mapping (본 연구 자체 정의)

본 연구의 정식화에 등장하는 기호와 코드 심볼/위치의 1:1 매핑. Phase 2 이후
신규로 추가될 항목은 TBD 로 표기.

| 정식화 기호 | 의미 | 코드 심볼 / 위치 |
|---|---|---|
| `M_t` | 시점 `t` 의 merged 관측 union 맵 (omniscient 금지) | `robot_agent_node.py merged_map` (line 75) |
| `s_i` | 로봇 i 상태 `{battery, capability_set, max_speed, coverage_percentage}` | `/{ns}/agent_state` (현재 FSM 문자열만, `robot_agent_node.py:67`; Phase 2 확장 예정) |
| `s_i^last` | 부재 로봇 last-known 상태 | TBD (Phase 2 신규: 마지막 합류 스냅샷 캐시) |
| `ω_j = (p_j, ℓ_j, I_j, μ_L^j)` | semantic task (위치·label·긴급도·필요역량) | TBD (Phase 2 신규 메시지 타입) |
| `Ω` | 발견된 task 집합 | TBD (`task_manager_node` 의 cache, Phase 2-3) |
| `u_j` (또는 `I_j`) | task `j` 긴급도 latent | VLM prompt 출력 |
| `R_j` (또는 `μ_L^j`) | task `j` 필요 역량 latent | TBD (명시 입력 vs VLM 추론 — `research-plan.md §4` 의 미결 결정) |
| `π` | 자연어 high-level policy ("인명구조 최우선" 등) | TBD (신규 ROS parameter on `task_manager_node`) |
| `C` | 현재 통신 연결 그룹 (랑데부 참여자) | `in_comm_robots` (`robot_agent_node.py:101, 319`) |
| `Ψ / a` | task → 로봇 할당 | `task_allocator.allocate()` 반환값 (`core/task_allocator.py:22-33`) |
| `J_pw` | priority-weighted completion time | TBD (평가 스크립트 신규) |
| `Δ` | 식 (6) 영역 외부 패널티 | `DELTA = 8.0` (`exploration_planner.py:21`) |
| `c_k` | 식 (6) 의 로봇 k 클러스터 중심 | `self.cluster_centers[k]` (`exploration_planner.py:179`) |
| `ζ_k` | 식 (6) 의 로봇 k 영역 | `self.cluster_zones[k]`, `zone_cells` (`exploration_planner.py:37`) |
| `γ` | `R_φ` 정책 unknown 위험 계수 | `gamma=0.5` (`rendezvous_manager.py:30`) |

**관측 (Phase 2 우선순위 시그널):** `s_i` 와 `ω_j` 가 둘 다 TBD 라는 사실은 현재
stack 의 어떤 토픽도 본 연구의 semantic 차원을 운반하지 못한다는 뜻이다. Phase 2
의 가장 큰 작업은 코드 사실보다 **메시지 스키마 정의** 와 **Gazebo world 의 task
spawn 메커니즘** 의 신규 설계다 (`research-plan.md §5` Phase 2).
