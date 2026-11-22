#!/usr/bin/env bash
# /entrypoint.sh — точка входа контейнера Participant.
# Запускатель организаторов вызывает: docker create ... --entrypoint /entrypoint.sh IMAGE <ping|T2|T3|T4|T5>
set -euo pipefail

TASK="${1:-}"

# ---------- ping: ровно один JSON в stdout, код 0, < 10 с реального времени ----------
# Здесь ничего не подключаем из ROS и не печатаем лишнего: любой лишний вывод в stdout ломает T1.
if [[ "$TASK" == "ping" ]]; then
  # T2 preserved from the supplied archive; T4 implements sensor odometry.
  # Official performance still requires validation on the organizer infrastructure.
  # При появлении T3: "preferred_speed_mps": число 0.1..0.6; при своей политике — "self_trained_rl": true.
  cat <<'JSON'
{"protocol_version": "1.0", "supported_tasks": ["T2", "T4"], "self_trained_rl": false, "preferred_speed_mps": null}
JSON
  exit 0
fi

# ---------- T2–T5: поднимаем ROS 2 и держим узлы до остановки контейнера ----------
# ROS_DOMAIN_ID, RMW_IMPLEMENTATION, CYCLONEDDS_URI передаёт запускатель — НЕ переопределяем.
set +u
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
source /opt/unitree_ws/install/setup.bash
source /opt/solution/install/setup.bash
set -u
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
mkdir -p "${ROS_LOG_DIR:-/tmp/ros_log}"

echo "[entrypoint] task=${TASK} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} RMW=${RMW_IMPLEMENTATION}" >&2

case "$TASK" in
  T2) exec ros2 launch go1_bringup t2.launch.py use_sim_time:=true ;;  # Safety Block
  T3) exec ros2 launch go1_bringup t3.launch.py use_sim_time:=true ;;  # RL-политика + Safety Block
  T4) exec ros2 launch go1_bringup t4.launch.py use_sim_time:=true ;;  # одометрия /odom + TF odom->trunk
  T5) exec ros2 launch go1_bringup t5.launch.py use_sim_time:=true ;;  # Nav2 + SLAM + одометрия + ArUco
  *)  echo "[entrypoint] unknown task: '${TASK}' (expected ping|T2|T3|T4|T5)" >&2; exit 2 ;;
esac
