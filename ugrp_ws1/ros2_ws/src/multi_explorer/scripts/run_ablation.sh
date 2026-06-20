#!/bin/bash
# scripts/run_ablation.sh — Phase 7 ablation 자동 실행 (heuristic vs vlm × seed)
# 각 run 을 시퀀스 완료(exploration_done.txt 생성) 또는 timeout 까지 폴링 후 종료·수집.
# run_phase1.sh 골격 재사용 + allocation_mode 외부 루프.
set -u

if [ ! -f /.dockerenv ]; then
  echo "ERROR: 컨테이너(ugrp_dev) 안에서만 실행" >&2
  exit 1
fi

MODES=(heuristic vlm)
SEEDS=(42 7 13 99 31 5 88 17 73 60)   # paired 10 seed (앞 2개 = smoke 재활용)
MAX_DURATION=1200      # 시퀀스(5 task + coverage 98%) 완료 대기 상한(초). vlm 호출 지연 여유.

# 인자로 기존 RESULT_DIR 주면 재사용(완료된 run skip). 없으면 새 폴더 생성.
RESULT_DIR="${1:-/ros2_ws/ablation_results/$(date +%Y%m%d_%H%M%S)}"
LOG_DIR=/ros2_ws/ablation_logs/$(basename "$RESULT_DIR")
mkdir -p "$RESULT_DIR" "$LOG_DIR"
echo "결과 폴더: $RESULT_DIR"

set +u   # ROS setup.bash 가 미정의 변수(AMENT_TRACE_SETUP_FILES 등) 참조 → source 동안만 -u 해제
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
set -u

# 모든 ROS2 노드 종료 + 잔류 확인(잔류 있으면 1 반환). run_phase1.sh 와 동일.
shutdown_all() {
  local pgid=$1
  kill -SIGINT  -"$pgid" 2>/dev/null || true; sleep 5
  kill -SIGTERM -"$pgid" 2>/dev/null || true; sleep 3
  kill -SIGKILL -"$pgid" 2>/dev/null || true
  for pat in "ros2 launch" "virtual_simulator" "slam_toolbox" "async_slam_toolbox" \
             "controller_server" "smoother_server" "planner_server" \
             "behavior_server" "bt_navigator" "waypoint_follower" \
             "velocity_smoother" "lifecycle_manager" \
             "robot_agent_node" "coordinator_node" "visualizer_node" "task_manager_node"; do
    pkill -SIGKILL -f "$pat" 2>/dev/null || true
  done
  sleep 3
  ros2 daemon stop 2>/dev/null || true; sleep 1
  ros2 daemon start 2>/dev/null || true; sleep 2
  local remaining
  remaining=$(ros2 node list 2>/dev/null | wc -l)
  echo "[shutdown] 잔류 노드 수: $remaining"
  [ "$remaining" -eq 0 ]
}

for MODE in "${MODES[@]}"; do
  for SEED in "${SEEDS[@]}"; do
    OUT="$RESULT_DIR/${MODE}/seed${SEED}"
    if [ -f "$OUT/exploration_done.txt" ]; then
      echo "=== mode=$MODE seed=$SEED — 이미 완료, skip(재활용) ==="
      continue
    fi
    RUN_ID="${MODE}_seed${SEED}_$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$OUT"
    echo "=== mode=$MODE seed=$SEED run_id=$RUN_ID ==="

    # setsid 로 별도 process group → group kill 가능. allocation_mode 로 heuristic/vlm 전환.
    setsid ros2 launch multi_explorer multi_explore_decentralized.launch.py \
      kmeans_seed:=${SEED} run_id:=${RUN_ID} allocation_mode:=${MODE} \
      > "$LOG_DIR/${MODE}_seed${SEED}.log" 2>&1 &
    PGID=$!

    # 시퀀스 완료(exploration_done.txt) 또는 timeout 폴링
    DONE_FILE=/ros2_ws/map_outputs/run_${RUN_ID}/exploration_done.txt
    ELAPSED=0; DONE=0
    while [ $ELAPSED -lt $MAX_DURATION ]; do
      sleep 10
      ELAPSED=$((ELAPSED + 10))
      if [ -f "$DONE_FILE" ]; then
        echo "[$MODE seed=$SEED] 시퀀스 완료 — ${ELAPSED}s"
        DONE=1; break
      fi
    done
    [ $DONE -eq 0 ] && echo "[$MODE seed=$SEED] timeout(${MAX_DURATION}s) — 미완"

    if ! shutdown_all "$PGID"; then
      # 잔류 노드는 다음 run 의 토픽/네임 충돌로 데이터 오염 → 중단.
      echo "FATAL: shutdown 실패 at mode=$MODE seed=$SEED (ts=$(date -Iseconds))" \
        | tee -a "$RESULT_DIR/abort.log"
      break 2
    fi

    # 결과 수집
    SRC=/ros2_ws/map_outputs/run_${RUN_ID}
    [ -f "$SRC/coverage.csv" ]         && cp "$SRC/coverage.csv"         "$OUT/"
    [ -f "$SRC/exploration_done.txt" ] && cp "$SRC/exploration_done.txt" "$OUT/"
    [ -d "$SRC/vlm" ]                  && cp -r "$SRC/vlm"                "$OUT/"
    grep -E "통신 완료|랑데뷰 타임아웃|\[ALLOC\]|\[TASK_ARRIVE\]|\[TASK_DONE\]|\[TASK_EXPIRED\]|\[VLM\]" \
         "$LOG_DIR/${MODE}_seed${SEED}.log" > "$OUT/events.txt" 2>/dev/null || : > "$OUT/events.txt"
  done
done

echo "=== Ablation 결과 집계 ==="
python3 /ros2_ws/src/multi_explorer/scripts/summarize_ablation.py --result_dir "$RESULT_DIR"
