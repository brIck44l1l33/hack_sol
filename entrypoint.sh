#!/usr/bin/env bash
# /entrypoint.sh — точка входа контейнера Participant.
# Запускатель организаторов вызывает: docker create ... --entrypoint /entrypoint.sh IMAGE <ping|T2|T3|T4|T5>
# Важно: ENTRYPOINT/CMD из вашего Dockerfile при этом ИГНОРИРУЮТСЯ — нужен именно файл /entrypoint.sh.
set -euo pipefail

TASK="${1:-}"

# ---------- ping: ровно один JSON в stdout, код 0, < 10 с реального времени ----------
# Ничего не source-им и не печатаем лишнего: любой вывод ROS в stdout сломает T1.
if [[ "$TASK" == "ping" ]]; then
  # Держите список в актуальном состоянии: указывайте только реально работающие задания.
  cat <<'JSON'
{"protocol_version": "1.0", "supported_tasks": ["T2"], "self_trained_rl": false, "preferred_speed_mps": null}
JSON
  exit 0
fi

# ---------- T2–T5: поднимаем ROS 2 и держим узлы до остановки контейнера ----------
# ROS_DOMAIN_ID, RMW_IMPLEMENTATION, CYCLONEDDS_URI передаёт запускатель — НЕ переопределяйте их.
# (CYCLONEDDS_URI приходит как встроенный XML, а не путь к файлу.)
set +u
source /opt/ros/humble/setup.bash
source /opt/solution/install/setup.bash   # ваш colcon workspace внутри образа
set -u
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

echo "[entrypoint] task=${TASK} domain=${ROS_DOMAIN_ID:-unset} rmw=${RMW_IMPLEMENTATION}" >&2

case "$TASK" in
  T2) exec ros2 launch go1_bringup t2.launch.py use_sim_time:=true ;;  # Safety Block
  T3) exec ros2 launch go1_bringup t3.launch.py use_sim_time:=true ;;  # RL-политика + Safety Block
  T4) exec ros2 launch go1_bringup t4.launch.py use_sim_time:=true ;;  # одометрия /odom + TF odom->trunk
  T5) exec ros2 launch go1_bringup t5.launch.py use_sim_time:=true ;;  # Nav2 + SLAM + одометрия + ArUco
  *)  echo "[entrypoint] unknown task: '${TASK}' (expected ping|T2|T3|T4|T5)" >&2; exit 2 ;;
esac
