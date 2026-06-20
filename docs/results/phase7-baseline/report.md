# Phase 7 1단계 — heuristic vs VLM Baseline Ablation 결과

본 연구 핵심 실험(Phase 7 ablation)의 **1단계 정직 baseline** 측정 결과. heuristic
(weighted-sum, IROS 2022 식12) 대 VLM(Gemini) task allocation 을 동일 조건에서 비교한다.

> 결론 한 줄: **VLM 이 task 완료율에서 명확·일관되게 우월(82% vs 44%, paired 8/8, Wilcoxon
> p=0.0078)하나, 이는 semantic 추론이 아니라 할당 전략 차이이며 baseline 공정성 점검이 필요하다.**

---

## 1. 메타데이터

| 항목 | 값 |
|---|---|
| 실행일 | 2026-06-19 ~ 2026-06-20 |
| 실험 단계 | Phase 7 **1단계** (정직 baseline — semantic·capability **미연결**) |
| 비교 모드 | `heuristic`(weighted-sum 식12) vs `vlm`(Gemini `gemini-2.5-flash`, temperature 0.1) |
| 표본 | seed 10개 × 2모드 = **20 run** (paired) |
| 맵 | `turtlebot3_house2` |
| 랑데부 주기 | 100초 (`RENDEZVOUS_PERIOD`) |
| run 상한 | `MAX_DURATION=1200s` |
| 러너 | `scripts/run_ablation.sh` |
| 집계 | `scripts/summarize_ablation.py` |
| 결과 원본 | 컨테이너 `/ros2_ws/ablation_results/20260619_200611/` (VLM 프롬프트·이미지·meta.json 포함) |
| 코드 상태 | 실험 시점 **미커밋** — `RENDEZVOUS_PERIOD=100`, `vlm_allocator` hallucination 계측, `run_ablation.sh`/`summarize_ablation.py`. (HEAD=`69bc6bc` + uncommitted) |

seed 목록: `[42, 7, 13, 99, 31, 5, 88, 17, 73, 60]` (앞 2개는 smoke 재활용).

---

## 2. 실험 설정

- **시퀀스 정의**: 한 run = `coverage 98% 도달 + 전 task done/failed`까지. 이 시점 `elapsed_sec`가 makespan.
- **task**: `config/scenario_tasks.yaml`의 5개. task별 deadline 상이(`deadline_from_discovery` 90~400s), `required_capability` A/B/C 부여(단, 1단계에선 **할당 로직이 capability 미사용**).
- **모드 전환**: 런치 인자 `allocation_mode:={heuristic,vlm}` (`task_manager_node.py:50-61`).
- **VLM 입력**: `merged_map`(관측 union) 이미지 + 로봇 상태(위치·battery)·task(위치·deadline·required_capability)·거리행렬. **GT world_map 미사용**(CLAUDE invariant).
- **재활용**: smoke(seed 42·7)의 완료 run 3개(`heuristic/42`, `heuristic/7`, `vlm/7`)는 `exploration_done.txt` 존재 시 skip. `vlm/42`는 smoke 때 timeout 미완이라 본실험에서 재실행.

### 미측정 (의도적, 2단계 보강 예정)

- **J_pw**(우선순위 가중 완료시간), **긴급 task first-response time**: task 개별 발견/완료 시각 로깅(`task_event.csv`)이 미구현. 또한 1단계엔 semantic 우선순위 `w`가 없어 J_pw 의미가 흐림. → 2단계에서 semantic 우선순위 도입과 함께 측정.

---

## 3. 측정 지표 정의

| 지표 | 정의 | 출처 |
|---|---|---|
| makespan | 시퀀스 완료까지 sim 경과(초). 미완(timeout)은 censored. | `exploration_done.txt` `elapsed_sec` |
| task completion | `task_done / task_total` (5점 만점) | `exploration_done.txt` |
| t98 | coverage 98% 최초 도달 시각(초) | `coverage.csv` |
| fallback rate | VLM→heuristic 회귀 비율 | `vlm/*/meta.json` `fallback_used` |
| VLM latency | Gemini 호출 ms(중앙값) | `meta.json` `latency_ms` |
| hallucination | 존재하지 않는 `task_id` 생성 횟수 | `meta.json` `hallucinated_task_ids` |
| missing | 응답 누락 로봇 수 | `meta.json` `n_missing` |
| rendezvous d/t | 랑데부 성공/타임아웃 | events 로그 |

---

## 4. 결과 — 모드별 평균 (각 10 run, 미완 1개씩 제외 집계)

| 지표 | heuristic | vlm |
|---|---|---|
| **task completion** | **44%** | **82%** |
| makespan (완료 run) | 660.3s | 520.3s |
| coverage 98% 도달(t98) | 541.4s | 500.3s |
| fallback rate | — | **0.00** |
| hallucination / missing | 0 / 0 | **0 / 0** |
| VLM latency(중앙값) | — | 12.8s |
| rendezvous 성공/실패 | 74 / 0 | 83 / 0 |
| 미완(timeout) | 1/10 (seed 60) | 1/10 (seed 88) |

---

## 5. Paired 비교 + 통계 검정

같은 seed에서 양 모드가 모두 완료한 **8 seed**(seed 60·88은 한쪽 미완이라 제외) 기준.

### Task completion (5점 만점)

| seed | 5 | 7 | 13 | 17 | 31 | 42 | 73 | 99 |
|---|---|---|---|---|---|---|---|---|
| heuristic | 3 | 2 | 2 | 3 | 1 | 2 | 3 | 2 |
| vlm | 5 | 5 | 3 | 4 | 4 | 4 | 4 | 4 |
| 차(vlm−heu) | +2 | +3 | +1 | +1 | +3 | +2 | +1 | +2 |

- 평균: heuristic **45.0%** vs vlm **82.5%**
- **8/8 seed 전부 VLM 우월** (한 번도 역전 없음)
- **Wilcoxon signed-rank: W=0, p=0.0078** → α=0.05에서 통계적으로 유의

### makespan (완료 run, 낮을수록 빠름)

8 paired 중 **VLM이 6/8에서 더 빠름**(seed 17·42만 heuristic이 빠름). 단 §7 해석 주의 —
heuristic의 낮은 makespan은 "빨리 완료"가 아니라 "빨리 포기"의 결과다(예: seed 13 heuristic은
1183.6s 걸리고도 2/5).

---

## 6. Per-run 전체

`ablation_runs.csv` 원본. 빈칸 = timeout 미완(done 파일 없음).

| seed | heu compl | heu makespan | heu t98 | vlm compl | vlm makespan | vlm t98 | vlm latency | vlm fb/halluc |
|---|---|---|---|---|---|---|---|---|
| 5 | 3/5 | 603.7 | 423.6 | 5/5 | 443.6 | 443.6 | 11189 | 0.00 / 0 |
| 7 | 2/5 | 603.7 | 423.6 | 5/5 | 423.6 | 283.6 | 12001 | 0.00 / 0 |
| 13 | 2/5 | 1183.6 | 1183.6 | 3/5 | 453.6 | 413.6 | 14517 | 0.00 / 0 |
| 17 | 3/5 | 503.6 | 503.6 | 4/5 | 673.7 | 673.7 | 11217 | 0.00 / 0 |
| 31 | 1/5 | 603.7 | 543.6 | 4/5 | 493.6 | 493.6 | 14423 | 0.00 / 0 |
| 42 | 2/5 | 603.7 | 453.6 | 4/5 | 683.7 | 683.7 | 21828 | 0.00 / 0 |
| 60 | — timeout | — | — | 4/5 | 453.5 | 453.5 | 12410 | 0.00 / 0 |
| 73 | 3/5 | 603.6 | 383.6 | 4/5 | 463.6 | 463.6 | 18080 | 0.00 / 0 |
| 88 | 2/5 | 603.6 | 323.5 | — timeout | — | — | 11681 | 0.00 / 0 |
| 99 | 2/5 | 633.6 | 633.6 | 4/5 | 593.6 | 593.6 | 13186 | 0.00 / 0 |

---

## 7. 비판적 해석 (중요)

### 7.1 이 우월성은 "semantic 추론"이 아니다

**현재는 1단계라 sim에 semantic 의미도 capability 매칭도 없다.** 두 모드가 보는 정보가
동일(거리·deadline·battery)한데 completion이 2배 차이 나는 원인은 **할당 전략**이다:

- **heuristic** (`core/task_allocator.py`): coalition **dormant(off)**, task **1:1 unique** 배정,
  feasible(`now+완료시간 ≤ deadline`) 안 되는 task엔 `−miss_penalty(1000)` → 그 로봇은 **EXPLORE(포기)**.
  즉 "지금 출발해 deadline 못 맞출 task는 아예 안 맡는다" → 보수적, 적게 완료.
- **vlm**: 프롬프트가 "시급/넓은 task엔 여러 로봇 배정(coalition) 가능", "도달 가능하면 배정"이라
  **더 적극적·유연** → 더 많이 시도·완료.

→ 결과는 **"VLM 의미 추론 우월"이 아니라 "VLM 적극 배정 vs heuristic 조기 포기"라는 전략 차이**.

### 7.2 baseline 약화 우려

`research-plan.md §3`은 "baseline을 일부러 약하게 만들면 RQ1 비교가 인공물"임을 경고한다.
heuristic의 coalition off가 부당하게 약한 baseline일 수 있다. **이 결과를 논문에 "VLM 우월"로
쓰기 전에, heuristic이 왜/언제 task를 포기하는지 + coalition을 켜면 격차가 줄어드는지 점검이
필수**다.

### 7.3 makespan 해석 주의

heuristic의 낮은 makespan은 "효율적"이 아니라 "조기 포기"의 부작용이다. completion과 분리해서
보면 오해를 부른다. **makespan은 반드시 completion과 함께 해석**한다.

### 7.4 긍정적 신호 (VLM 안전성)

20 VLM 호출 전체에서 **fallback 0, hallucination 0, missing 0**. capability hard-filter 없이도
VLM이 존재하지 않는 task를 만들거나 응답을 누락하지 않았다(RQ4 관련 긍정 신호). latency 중앙값
12.8s(범위 11~22s).

---

## 8. 한계

- **J_pw·긴급 first-response 미측정** (task 개별 시각 로깅 미구현 + 1단계 semantic 부재).
- **미완 각 1개** (heuristic seed 60, vlm seed 88 — 1200s timeout). makespan censored, completion 집계 제외.
- **통계 검정은 completion만** Wilcoxon. makespan·t98 등은 미검정.
- **단일 맵**(turtlebot3_house2). 시나리오 다양성 부족(`research-plan §8 R2`).
- semantic·capability 미연결이라 **RQ1 본질(의미·역량 우월)은 아직 검증 못 함** — 2단계 대상.

---

## 9. 재현 방법

```bash
# 컨테이너(ugrp_dev) 안에서
bash /ros2_ws/src/multi_explorer/scripts/run_ablation.sh
#   또는 기존 결과 폴더 재사용(완료 run skip):
bash /ros2_ws/src/multi_explorer/scripts/run_ablation.sh /ros2_ws/ablation_results/<TS>

# 집계
python3 /ros2_ws/src/multi_explorer/scripts/summarize_ablation.py \
  --result_dir /ros2_ws/ablation_results/<TS>
```

설정: `run_ablation.sh`의 `SEEDS`(10개), `MODES`(heuristic/vlm), `MAX_DURATION`(1200).

---

## 10. 다음 단계

1. **baseline 공정성 점검 (권장 선행)** — heuristic의 task 포기 메커니즘을 task별로 분석,
   coalition을 켰을 때 격차 변화 확인. 공정한 baseline 확보 후라야 2단계 결과도 신뢰받는다.
2. **2단계 — semantic·capability 연결** — task label을 semantic으로(fire/victim/…), 우선순위
   `w` 도입, heuristic hard-filter + VLM 입력에 `capability_set` 연결 → capability-match rate·J_pw로
   진짜 RQ1(의미·역량 우월) 검증.

---

## 11. 첨부 파일

| 파일 | 내용 |
|---|---|
| `ablation_runs.csv` | per-run 원본(20 run) |
| `raw_run_log.txt` | 본실험 17 run 진행 로그 + 최종 집계 출력 |
| `raw_run_log_smoke.txt` | 초기 smoke 4 run 로그(재활용 3개 원본 포함) |
| 컨테이너 `/ros2_ws/ablation_results/20260619_200611/` | 전체 원본 — 각 run의 `coverage.csv`·`exploration_done.txt`·`events.txt`, VLM의 `vlm/seq_*/`(prompt.txt·state.json·image.png·response_raw.txt·parsed.json·meta.json) |
