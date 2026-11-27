# Финальный образ решения (то, что сдаётся). Сборка из корня репозитория:
#   docker build --platform linux/amd64 -f docker/Dockerfile.base -t hack_sol-base:latest .
#   docker build --platform linux/amd64 -f docker/Dockerfile -t hack_sol:dev .
#
# Контракт T1.2: исполняемый /entrypoint.sh, аргумент ping | T2 | T3 | T4 | T5.
# Запускатель организаторов сам вызывает docker create --entrypoint /entrypoint.sh IMAGE <аргумент>,
# поэтому ENTRYPOINT/CMD ниже нужны только для удобного ручного запуска.
ARG BASE=hack_sol-base:latest
FROM ${BASE}

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ---- 0. Зависимости T2/T3/T4 (CPU) ---------------------------------------------
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-opencv \
        ros-${ROS_DISTRO}-cv-bridge \
        build-essential cmake libeigen3-dev \
        ros-${ROS_DISTRO}-ament-cmake ros-${ROS_DISTRO}-rclcpp \
        ros-${ROS_DISTRO}-sensor-msgs ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-std-msgs \
        ros-${ROS_DISTRO}-gazebo-msgs ros-${ROS_DISTRO}-diagnostic-msgs \
        ros-${ROS_DISTRO}-tf2 ros-${ROS_DISTRO}-tf2-ros \
        ros-${ROS_DISTRO}-urdf ros-${ROS_DISTRO}-robot-localization \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir 'numpy==1.26.4' 'PyYAML==6.0.2' \
        mujoco==3.3.7 onnxruntime==1.22.1

# T5 additions are separate: the existing base and T4 math are unchanged.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-navigation2 ros-${ROS_DISTRO}-nav2-bringup \
        ros-${ROS_DISTRO}-nav2-smac-planner ros-${ROS_DISTRO}-nav2-regulated-pure-pursuit-controller \
        ros-${ROS_DISTRO}-nav2-collision-monitor ros-${ROS_DISTRO}-slam-toolbox \
        ros-${ROS_DISTRO}-tf2-ros-py ros-${ROS_DISTRO}-cv-bridge \
        python3-opencv \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir 'scipy==1.11.4'

ARG T5_CONTROLLER_PROFILE=dwb
RUN if [[ "$T5_CONTROLLER_PROFILE" == mppi ]]; then \
        apt-get update && apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-nav2-mppi-controller \
        && rm -rf /var/lib/apt/lists/*; \
    else test "$T5_CONTROLLER_PROFILE" = dwb; fi

# ---- 1. Исходники и сборка workspace решения -----------------------------------------
# Пакеты без package.xml (пока только README) colcon просто пропускает.
RUN install -d -m 0755 -o ros -g "$(id -gn ros)" /opt/solution "${ROS_LOG_DIR:-/tmp/ros_log}"
USER ros
COPY --chown=ros src /opt/solution/src
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source /opt/unitree_ws/install/setup.bash \
    && cd /opt/solution \
    && python3 -c 'from ament_index_python.packages import get_package_prefix; [get_package_prefix(p) for p in ("dwb_core", "dwb_plugins", "dwb_critics", "nav2_rotation_shim_controller")]' \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# ---- 2. Веса моделей (T3) — внутри образа, интернета при испытании нет ------------------
COPY --chown=ros models /opt/solution/models
# Host diagnostic tools are deliberately excluded from the runtime image.

# ---- 3. Точка входа ------------------------------------------------------------------
COPY --chown=ros entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
    && chmod -R a+rX /opt/solution \
    && test -f /opt/solution/install/setup.bash \
    && python3 -c 'import cv2, scipy; assert hasattr(cv2, "aruco")'

# Привязка образа к коммиту (заполняется при сборке: --build-arg GIT_SHA=$(git rev-parse HEAD)).
ENV GO1_T5_CONTROLLER_PROFILE=${T5_CONTROLLER_PROFILE}
RUN case "$GO1_T5_CONTROLLER_PROFILE" in mppi|dwb) ;; *) exit 2 ;; esac

ARG GIT_SHA=unknown
LABEL org.opencontainers.image.revision="${GIT_SHA}"

# ---- 4. Не-root пользователь (T1.1) -------------------------------------------------
USER ros
WORKDIR /home/ros
# Проверка прав от того же пользователя, который запускает participant.
RUN test "$(id -u)" -ne 0 \
    && python3 -c 'import os, tempfile; tempfile.TemporaryDirectory(dir=os.environ["ROS_LOG_DIR"]).cleanup()'

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ping"]
