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
ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ---- 0. Установка Python-зависимостей (T2) ------------------------------------------
RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-pip libeigen3-dev build-essential cmake python3-numpy \
       ros-${ROS_DISTRO}-robot-localization ros-${ROS_DISTRO}-urdf \
       ros-${ROS_DISTRO}-gazebo-msgs ros-${ROS_DISTRO}-diagnostic-msgs \
       ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-nav-msgs \
       ros-${ROS_DISTRO}-ament-cmake ros-${ROS_DISTRO}-rclcpp \
       ros-${ROS_DISTRO}-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir mujoco==3.3.7

# Администратор только подготавливает каталоги; все файлы решения создаёт ros.
RUN install -d -m 0755 -o ros -g "$(id -gn ros)" /opt/solution /tmp/ros_log
USER ros
WORKDIR /opt/solution
RUN test "$(id -un)" = ros \
    && test "$(id -u)" -ne 0 \
    && python3 -c 'import os, tempfile; tempfile.TemporaryDirectory(dir=os.environ["ROS_LOG_DIR"]).cleanup()'

# ---- 1. Исходники и сборка workspace решения -----------------------------------------
# Пакеты без package.xml (пока только README) colcon просто пропускает.
COPY --chown=ros src /opt/solution/src
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source /opt/unitree_ws/install/setup.bash \
    && cd /opt/solution \
    && colcon build --executor sequential --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
    && colcon test --merge-install --packages-select go1_odometry --event-handlers console_direct+ \
    && colcon test-result --verbose \
    && rm -rf build log

# ---- 2. Веса моделей (T3) — внутри образа, интернета при испытании нет ------------------
COPY --chown=ros models /opt/solution/models
COPY --chown=ros tools /opt/solution/tools
COPY --chown=ros tests /opt/solution/tests

# ---- 3. Точка входа ------------------------------------------------------------------
COPY --chown=ros entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
    && chmod -R a+rX /opt/solution \
    && test -f /opt/solution/install/setup.bash

# Привязка образа к коммиту (заполняется при сборке: --build-arg GIT_SHA=$(git rev-parse HEAD)).
ARG GIT_SHA=unknown
LABEL org.opencontainers.image.revision="${GIT_SHA}"

# ---- 4. Рабочая папка при запуске ---------------------------------------------------
WORKDIR /home/ros

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ping"]
