#!/bin/bash
# scripts/run_phase1.sh — Phase 1 5-seed 자동 실행 + 결과 수집
# 계획서 crystalline-stargazing-gizmo.md §C-3
set -u  # set -e 는 의도적 미적용: 한 seed 실패해도 나머지 진행

# 컨테이너 환경 가드 — 호스트에서 실행 차단
if [ ! -f /.dockerenv ]; then
  echo "ERROR: 이 스크립트는 ugrp_ws1 컨테이너 안에서만 실행" >&2
  exit 1
fi

SEEDS=(42 7 13 99 31)
MAX_DURATION=600           # 10분 timeout

# RESULT_DIR 는 매 run 마다 timestamp 폴더 — 이전 결과 보존
RUN_TS=$(date +%Y%m%d_%H%M%S)
RESULT_DIR=/ros2_ws/phase1_results/${RUN_TS}
LOG_DIR=/ros2_ws/phase1_logs/${RUN_TS}
mkdir -p "$RESULT_DIR" "$LOG_DIR"
echo "결과 폴더: $RESULT_DIR"

# bc 미설치 환경 대응 — python3 비교 헬퍼
ge_95() {
  python3 -c "import sys; sys.exit(0 if float('$1') >= 95.0 else 1)"
}

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# 모든 ROS2 노드 종료 + 잔류 확인. 잔류 있으면 1 반환.
shutdown_all() {
  local pgid=$1
  # 1) graceful SIGINT to group
  kill -SIGINT -"$pgid" 2>/dev/null || true
  sleep 5
  # 2) SIGTERM
  kill -SIGTERM -"$pgid" 2>/dev/null || true
  sleep 3
  # 3) SIGKILL
  kill -SIGKILL -"$pgid" 2>/dev/null || true

  # 광범위 패턴 정리 (launch 노드 전체)
  for pat in "ros2 launch" "virtual_simulator" "slam_toolbox" "async_slam_toolbox" \
             "controller_server" "smoother_server" "planner_server" \
             "behavior_server" "bt_navigator" "waypoint_follower" \
             "velocity_smoother" "lifecycle_manager" \
             "robot_agent_node" "coordinator_node" "visualizer_node"; do
    pkill -SIGKILL -f "$pat" 2>/dev/null || true
  done
  sleep 3

  # 잔류 확인 — ros2 daemon 재시작 후 node list
  ros2 daemon stop 2>/dev/null || true
  sleep 1
  ros2 daemon start 2>/dev/null || true
  sleep 2
  local remaining
  remaining=$(ros2 node list 2>/dev/null | wc -l)
  echo "[shutdown] 잔류 노드 수: $remaining"
  [ "$remaining" -eq 0 ]
}

for SEED in "${SEEDS[@]}"; do
  RUN_ID="seed${SEED}_$(date +%Y%m%d_%H%M%S)"
  echo "=== seed=$SEED  run_id=$RUN_ID ==="

  # setsid 로 별도 process group 생성 → group kill 가능
  setsid ros2 launch multi_explorer multi_explore_decentralized.launch.py \
    kmeans_seed:=${SEED} run_id:=${RUN_ID} \
    > "$LOG_DIR/seed${SEED}.log" 2>&1 &
  LAUNCH_PID=$!
  # process group id = PID of setsid leader
  PGID=$LAUNCH_PID

  # 10초마다 coverage 확인
  ELAPSED=0
  DONE=0
  while [ $ELAPSED -lt $MAX_DURATION ]; do
    sleep 10
    ELAPSED=$((ELAPSED + 10))
    CSV=/ros2_ws/map_outputs/run_${RUN_ID}/coverage.csv
    if [ -f "$CSV" ]; then
      LAST=$(tail -1 "$CSV" | cut -d',' -f2)
      # 헤더만 있는 빈 csv 방어
      if [ -n "$LAST" ] && [ "$LAST" != "coverage_pct" ] && ge_95 "$LAST"; then
        echo "[seed=$SEED] 95% 도달 — ${ELAPSED}s"
        DONE=1; break
      fi
    fi
  done

  [ $DONE -eq 0 ] && echo "[seed=$SEED] timeout(${MAX_DURATION}s) — 미도달"

  # 종료 + 검증
  if ! shutdown_all "$PGID"; then
    # 잔류 노드가 있으면 다음 seed 에서 토픽/네임 충돌로 데이터 오염.
    # 자동 재실행 불가 — 운영자가 docker compose restart 후 남은 seed 재시작.
    {
      echo "FATAL: shutdown failed at seed=$SEED (ts=$(date -Iseconds))"
      echo "completed_seeds_so_far: 위 echo \"[seed=...]\" 로그 참고"
      echo "복구 절차:"
      echo "  1) docker compose restart"
      echo "  2) 이 스크립트의 SEEDS 배열에서 완료된 seed 제거 후 재실행"
    } | tee -a "$RESULT_DIR/abort.log"
    break  # 후속 seed 중단
  fi

  # 결과 수집
  OUT_DIR=/ros2_ws/map_outputs/run_${RUN_ID}
  if [ -f "${OUT_DIR}/coverage.csv" ]; then
    cp "${OUT_DIR}/coverage.csv" "$RESULT_DIR/coverage_seed${SEED}.csv"
  else
    echo "elapsed_sec,coverage_pct" > "$RESULT_DIR/coverage_seed${SEED}.csv"
    echo "[seed=$SEED] coverage.csv 없음 — 빈 파일 생성"
  fi
  grep -E "통신 완료|랑데뷰 타임아웃|\[GOAL_ASSIGN\]|\[GT_MERGE\]|\[COVERAGE\] robot.* sub-cell residual" \
       "$LOG_DIR/seed${SEED}.log" \
       > "$RESULT_DIR/events_seed${SEED}.txt" 2>/dev/null || \
       : > "$RESULT_DIR/events_seed${SEED}.txt"
done

echo "=== Phase 1 결과 요약 ==="
python3 /ros2_ws/src/multi_explorer/scripts/summarize_phase1.py \
  --result_dir "$RESULT_DIR"
