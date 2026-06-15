# UGRP Multi-Robot Exploration

DGIST UGRP 멀티로봇 탐색 프로젝트. 통신 단절 멀티로봇이 랑데부 시점에 호출하는
VLM 기반 semantic task allocation 을 연구 기여로 한다. 본 repo 는 재현 가능한
baseline stack (Phase 1) + 연구 문서 스냅샷이다.

## 빠른 시작 (다른 컴퓨터에서 재현)

사전 요구: Ubuntu 22.04/20.04, Docker + Docker Compose v2, X11 (GUI 용).

```bash
git clone https://github.com/ayunlee/ugrp_rendezvous_briefing.git
cd ugrp_rendezvous_briefing/ugrp_ws1
./setup.sh                  # Docker 이미지 빌드 + colcon build (최초 10~20분)
docker compose up -d
docker compose exec ros2_humble bash
ros2 launch multi_explorer multi_explore_decentralized.launch.py
```

자세한 진입은 `docs/onboarding.md`, Docker/xhost/GUI 트러블슈팅은 `ugrp_ws1/README.md` 참조.

## 문서

- `docs/onboarding.md` — 30분 진입
- `docs/architecture.md` — 노드·토픽·FSM 전체 그림
- `docs/api-reference.md` — 토픽·상수·JSON 스키마
- `docs/module-contracts.md` — 모듈 input/output 계약
- `docs/research-plan.md` — RQ·ablation·Phase 로드맵·평가 지표
- `docs/paper-notes.md` — 인용 논문 노트 + 수식↔코드 매핑

## 진행 상태

- Phase 1 (stack 안정화) 완료: frontier·K-means(식 6)·rendezvous(식 8)·FSM·Nav2·
  MapMerger·virtual_simulator 동작.
- `core/task_allocator.py`·`nodes/task_manager_node.py`·`core/conflict_resolver.py`
  는 stub — 본 연구(VLM semantic task allocation) 대상.

## repo 미포함 외부 자료

용량·저작권 사유로 `reference/`·`reference_code/` 는 제외(.gitignore). 필요 시 아래에서
받아 해당 폴더에 배치한다.

인용 논문 (`reference/`):
- IROS 2022 — Bramblett, Peddi, Bezzo. "Coordinated Multi-Agent Exploration, Rendezvous,
  & Task Allocation in Unknown Environments with Limited Connectivity." (주 baseline)
- COMRES-VLM — arXiv 2509.26324
- ROSClaw — hierarchical semantic-physical framework

외부 코드 (`reference_code/`):
- IROS 2022 MATLAB 원본 (task_allocator 구현 참고원):
  https://github.com/laurenbramblett/Coordinated-Multi-Agent-Exploration-Rendezvous-Task-Allocation-in-Unknown-Environments @ 752eb62
- Jazzy-Multi-Robot-Sandbox:
  https://github.com/multirobotplayground/Jazzy-Multi-Robot-Sandbox @ dbda1a2

빌드 시 자동 clone (`ugrp_ws1/docker/Dockerfile`):
- multirobot map_merge: https://github.com/robo-friends/m-explore-ros2 (branch main)
