# syntax=docker/dockerfile:1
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

# ---- 0. Установка Python-зависимостей (T2) ------------------------------------------
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-opencv \
        ros-humble-cv-bridge \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir mujoco==3.3.7

# ---- 1. Исходники и сборка workspace решения -----------------------------------------
# Пакеты без package.xml (пока только README) colcon просто пропускает.
COPY src /opt/solution/src
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
    && source /opt/unitree_ws/install/setup.bash \
    && cd /opt/solution \
    && colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

# ---- 2. Веса моделей (T3) — внутри образа, интернета при испытании нет ------------------
COPY models /opt/solution/models

# ---- 3. Точка входа ------------------------------------------------------------------
COPY entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
    && chmod -R a+rX /opt/solution \
    && test -f /opt/solution/install/setup.bash

# Привязка образа к коммиту (заполняется при сборке: --build-arg GIT_SHA=$(git rev-parse HEAD)).
ARG GIT_SHA=unknown
LABEL org.opencontainers.image.revision="${GIT_SHA}"

# ---- 4. Не-root пользователь (T1.1) -------------------------------------------------
USER ros
WORKDIR /home/ros

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ping"]
