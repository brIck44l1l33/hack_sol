# Шпаргалка Docker

### *Docker — это система контейнеризации. Она упаковывает программу вместе со всеми зависимостями (ОС, библиотеки, ROS 2, наш код) в образ, который одинаково запускается на любом компьютере. В хакатоне всё — и симулятор, и наше решение — работает в Docker-контейнерах.*

<p align="center">
  <img src="./.img/docker.png" width="70%" alt="Схема контейнеров хакатона">
</p>

---
## Содержание

1. [Основные понятия](#основные-понятия)
2. [Настройка Docker](#настройка-docker)
3. [Образы](#образы)
4. [Сборка образов](#сборка-образов)
5. [Контейнеры](#контейнеры)
6. [Реестр (Harbor)](#реестр-harbor)
7. [Docker Compose](#docker-compose)
8. [Очистка диска](#очистка-диска)
9. [Наши образы: что где лежит](#наши-образы-что-где-лежит)
10. [Запуск нашего контейнера с любой задачей](#запуск-нашего-контейнера-с-любой-задачей)
11. [Сценарии](#сценарии)
12. [Частые ошибки](#частые-ошибки)

---
## Основные понятия

- **Образ (image)** — «слепок» файловой системы с программой и всеми зависимостями. Неизменяемый. Аналог: установочный диск.
  Примеры у нас: `hack_sol-base:latest`, `hack_sol:dev`, `go1-sim:v1.0`.
- **Контейнер (container)** — запущенный экземпляр образа. Из одного образа можно запустить сколько угодно контейнеров. Всё, что меняется внутри контейнера, **пропадает при его удалении**, а образ остаётся прежним.
- **Dockerfile** — рецепт сборки образа: с какого образа начать (`FROM`), что установить (`RUN`), что скопировать (`COPY`), от какого пользователя запускать (`USER`).
- **Слой (layer)** — результат одной инструкции Dockerfile. Слои **кэшируются**: если инструкция и всё, что выше неё, не изменились, Docker берёт слой из кэша и не выполняет его заново. Поэтому редко меняющиеся вещи (apt-пакеты) пишут вверху, а часто меняющиеся (наш код) — внизу.
- **Тег (tag)** — имя версии образа после двоеточия: `hack_sol:dev`, `go1-sim:v1.0`. Без тега подразумевается `:latest`.
- **Digest** — неизменяемый отпечаток образа вида `sha256:...`. Тег можно перевесить на другой образ, digest — нет. Поэтому **сдаётся образ по digest**.
- **Реестр (registry)** — сервер для хранения образов. У нас это Harbor организаторов `registry.cookcloud.ru`. Аналог GitHub, только для образов.
- **Контекст сборки** — каталог, который отправляется Docker при сборке (точка в конце `docker build ... .`). Что не нужно образу, исключается через `.dockerignore`.
- **Entrypoint** — программа, которая запускается при старте контейнера. У нас это `/entrypoint.sh`, ему передаётся аргумент: `ping`, `T2`, `T3`, `T4` или `T5`.

Как это связано между собой:

```
Dockerfile --docker build-->  Образ  --docker run-->  Контейнер
                                |
                          docker push / pull
                                |
                         Реестр (Harbor)
```

---
## Настройка Docker

Проверить, что Docker установлен и работает
```bash
docker info
```

Версии Docker и плагинов (нужны `buildx` и `compose`)
```bash
docker --version
docker buildx version
docker compose version
```

Запускать Docker без `sudo` (после команды нужно **перелогиниться**)
```bash
sudo usermod -aG docker $USER
```

Проверить, что всё работает без `sudo`
```bash
docker run --rm hello-world
```

---
## Образы

Список локальных образов
```bash
docker images
```

Скачать образ из реестра
```bash
docker pull <образ>:<тег>
```

Скачать образ под нужную платформу (у нас всегда `linux/amd64`)
```bash
docker pull --platform linux/amd64 <образ>:<тег>
```

Дать образу ещё одно имя (новый тег на тот же образ, копии не создаётся)
```bash
docker tag <старое_имя>:<тег> <новое_имя>:<тег>
```

Удалить образ
```bash
docker rmi <образ>:<тег>
```

Подробная информация об образе (JSON)
```bash
docker image inspect <образ>
```

Платформа образа (должно быть `linux/amd64`)
```bash
docker image inspect <образ> --format '{{.Os}}/{{.Architecture}}'
```

Пользователь, от которого запускается образ (должен быть не root)
```bash
docker image inspect <образ> --format '{{.Config.User}}'
```

Метки образа (у нас там хеш коммита)
```bash
docker image inspect <образ> --format '{{json .Config.Labels}}'
```

Из каких слоёв состоит образ и сколько весит каждый
```bash
docker history <образ>
```

---
## Сборка образов

Собрать образ из Dockerfile в текущем каталоге
```bash
docker build -t <имя>:<тег> .
```

Собрать из Dockerfile, лежащего в другом месте (`-f`)
```bash
docker build -f docker/Dockerfile -t hack_sol:dev .
```

Собрать под нужную платформу (**у нас обязательно**)
```bash
docker build --platform linux/amd64 -f docker/Dockerfile -t hack_sol:dev .
```

Передать аргумент сборки (`ARG` в Dockerfile)
```bash
docker build --build-arg GIT_SHA=$(git rev-parse HEAD) ...
```

Собрать без кэша, все слои заново (если подозреваете, что кэш «залип»)
```bash
docker build --no-cache ...
```

Подробный вывод сборки (видно вывод каждой команды — удобно при ошибках)
```bash
docker build --progress=plain ...
```

Собрать и сразу отправить в реестр (без сохранения локально)
```bash
docker buildx build --platform linux/amd64 -t <реестр>/<образ>:<тег> --push .
```

### Как работает кэш

```
FROM ...                  # ← меняется редко
RUN apt-get install ...   # ← долго (минуты), но кэшируется
COPY src ...              # ← меняется при каждой правке кода
RUN colcon build          # ← пересобирается после COPY
```

Если изменился слой — все слои **ниже** него пересобираются. Поэтому у нас образ разделён на два файла:
- `Dockerfile.base` — всё тяжёлое и редко меняющееся;
- `Dockerfile` — только наш код.

---
## Контейнеры

### Запуск

Запустить контейнер (основные флаги разобраны ниже)
```bash
docker run [флаги] <образ> [аргументы]
```

| Флаг | Что делает |
|---|---|
| `--rm` | Удалить контейнер после остановки (чтобы не копился мусор) |
| `-it` | Интерактивный режим с терминалом (для `bash`) |
| `-d` | Запустить в фоне |
| `--name <имя>` | Задать имя контейнеру |
| `--network host` | Использовать сеть хоста. **Нужно для связи с симулятором по ROS 2** |
| `--network none` | Без сети вообще (проверка работы без интернета) |
| `--entrypoint <прог>` | Подменить точку входа (например, на `bash`) |
| `-e ИМЯ=значение` | Передать переменную окружения |
| `-v <хост>:<контейнер>` | Подключить каталог хоста внутрь контейнера |
| `--platform linux/amd64` | Платформа |

Зайти в образ с терминалом и осмотреться (контейнер удалится после `exit`)
```bash
docker run --rm -it --entrypoint bash hack_sol:dev
```

Вызвать наш `ping` так же, как это делают организаторы
```bash
docker run --rm --network none --entrypoint /entrypoint.sh hack_sol:dev ping
```

### Управление

Список запущенных контейнеров
```bash
docker ps
```

Список всех контейнеров, включая остановленные
```bash
docker ps -a
```

Найти контейнер по части имени
```bash
docker ps --filter name=participant
```

Логи контейнера
```bash
docker logs <контейнер>
```

Логи в реальном времени (`Ctrl+C` — выйти из просмотра, контейнер продолжит работать)
```bash
docker logs -f <контейнер>
```

Последние 50 строк логов
```bash
docker logs --tail 50 <контейнер>
```

Открыть терминал в **уже запущенном** контейнере
```bash
docker exec -it <контейнер> bash
```

Выполнить одну команду в запущенном контейнере
```bash
docker exec <контейнер> ls /opt/solution
```

Остановить контейнер (мягко, SIGTERM)
```bash
docker stop <контейнер>
```

Убить контейнер (сразу, SIGKILL)
```bash
docker kill <контейнер>
```

Удалить остановленный контейнер
```bash
docker rm <контейнер>
```

Удалить контейнер, даже если запущен
```bash
docker rm -f <контейнер>
```

Скопировать файл из контейнера на хост (и наоборот)
```bash
docker cp <контейнер>:/путь/в/контейнере ./куда
docker cp ./файл <контейнер>:/путь/в/контейнере
```

Загрузка CPU и памяти контейнерами
```bash
docker stats
```

Подробная информация о контейнере (переменные, сеть, код выхода)
```bash
docker inspect <контейнер>
```

Переменные окружения контейнера
```bash
docker inspect <контейнер> --format '{{range .Config.Env}}{{println .}}{{end}}'
```

---
## Реестр (Harbor)

Войти в реестр организаторов (логин и пароль выдают организаторы)
```bash
docker login registry.cookcloud.ru
```

Выйти
```bash
docker logout registry.cookcloud.ru
```

Отправить образ в реестр (имя образа должно начинаться с адреса реестра)
```bash
docker push registry.cookcloud.ru/<проект>/<образ>:<тег>
```

Узнать digest образа в реестре
```bash
docker buildx imagetools inspect registry.cookcloud.ru/<проект>/<образ>:<тег>
```

Скачать образ строго по digest (так образ скачивают организаторы)
```bash
docker pull --platform linux/amd64 registry.cookcloud.ru/<проект>/<образ>@sha256:<digest>
```

| Адрес | Что это |
|---|---|
| `registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0` | Симулятор организаторов |
| `registry.cookcloud.ru/base_images/ros2-base-humble-amd64:v1.0.1` | Базовый образ ROS 2 организаторов (наш `Dockerfile.base` строится на нём) |
| `registry.cookcloud.ru/go1-hackathon-remote-stage-<team>/<team>` | **Наш** репозиторий образов для сдачи |

> ⚠️ Пароль от Harbor никогда не коммитим в git и не пишем в общий чат.

---
## Docker Compose

Compose запускает несколько контейнеров по описанию из `docker-compose.yml`. **Наше решение Compose не использует** (по ТЗ наш контейнер запускается через Docker CLI), но им пользуется `run_local.py` для запуска симулятора. Команды пригодятся для диагностики.

Список проектов Compose
```bash
docker compose ls
```

Контейнеры проекта (`run_local.py` называет проект `go1-local-<id>`, видно в строке `Run=...`)
```bash
docker compose -p <проект> ps
```

Остановить и удалить контейнеры проекта (если `run_local.py` завершился аварийно)
```bash
docker compose -p <проект> down
```

---
## Очистка диска

Образы ROS 2 и симулятора весят гигабайты. Периодически чистите мусор.

Сколько места занимает Docker
```bash
docker system df
```

Удалить остановленные контейнеры
```bash
docker container prune
```

Удалить «висячие» образы (старые версии, оставшиеся без тега после пересборки)
```bash
docker image prune
```

Очистить кэш сборки (следующая сборка будет долгой!)
```bash
docker builder prune
```

Удалить всё неиспользуемое разом (контейнеры, сети, висячие образы, кэш)
```bash
docker system prune
```

> ⚠️ `docker system prune -a` удаляет **все** образы без запущенных контейнеров, включая `go1-sim` и `hack_sol-base`. Их придётся скачивать и собирать заново.

---
## Наши образы: что где лежит

### Какие образы есть

| Образ | Откуда | Когда пересобирать |
|---|---|---|
| `go1-sim:v1.0` | `docker pull` из Harbor организаторов | Никогда (только если организаторы выпустят новую версию) |
| `hack_sol-base:latest` | `docker/Dockerfile.base` | Когда добавляем системные зависимости (apt, pip) |
| `hack_sol:dev` | `docker/Dockerfile` (на основе `hack_sol-base`) | После каждого изменения кода в `src/`, `models/`, `entrypoint.sh` |

### Что внутри `hack_sol:dev`

| Путь в образе | Что там |
|---|---|
| `/entrypoint.sh` | Точка входа: `ping` / `T2` / `T3` / `T4` / `T5` (копия `entrypoint.sh` из репозитория) |
| `/opt/ros/humble/` | ROS 2 Humble |
| `/opt/unitree_ws/install/` | Сообщения `unitree_go` (`LowCmd`, `LowState`) |
| `/opt/solution/src/` | Наш код (копия `src/`) |
| `/opt/solution/install/` | Собранные наши пакеты (`colcon build`) |
| `/opt/solution/models/` | Веса моделей (копия `models/`) |
| `/home/ros/` | Домашний каталог пользователя `ros` |
| `/tmp/ros_log/` | Логи ROS 2 (`ROS_LOG_DIR`) |

### Переменные окружения

| Переменная | Кто задаёт | Значение |
|---|---|---|
| `ROS_DOMAIN_ID` | Запускатель | Номер ROS-домена, **общий с симулятором** |
| `RMW_IMPLEMENTATION` | Образ и запускатель | `rmw_cyclonedds_cpp` |
| `CYCLONEDDS_URI` | Запускатель | Настройки Cyclone DDS (XML прямо в переменной) |
| `ROS_LOCALHOST_ONLY` | Запускатель | `0` |
| `ROS_DISTRO` | Образ | `humble` |
| `ROS_LOG_DIR` | Образ | `/tmp/ros_log` |
| `ODOM_SOURCE`, `NAV_MODE` | `run_local.py`, **только если заданы на хосте** | Пробрасываются как есть; можно использовать для локальной отладки |

> ❗ `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` **нельзя переопределять** ни в коде, ни в launch-файлах, ни в `.bashrc` образа — иначе контейнер не увидит симулятор.

### Пользователь

Контейнер работает от пользователя `ros` (UID 1000), а не от root — это требование ТЗ. Поэтому писать можно только в `/home/ros` и `/tmp`.

---
## Запуск нашего контейнера с любой задачей

### Как это устроено

Все команды `run_local.py` выполняются **из каталога репозитория организаторов** `go1-simulator-public`.

1. `run_local.py` запускает контейнер симулятора в режиме нужной задачи.
2. Ждёт, пока симулятор будет готов (`Simulator ready`).
3. Запускает наш контейнер: `docker create --network host --entrypoint /entrypoint.sh hack_sol:dev <Tx>` с переменными `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`.
4. Наш `/entrypoint.sh Tx` выполняет `ros2 launch go1_bringup tx.launch.py use_sim_time:=true`.
5. `run_local.py` следит за обоими контейнерами. Если наш контейнер завершится сам — это ошибка (`exited unexpectedly`).
6. `Ctrl+C` останавливает и удаляет оба контейнера.

### Подготовка (один раз на терминал)

```bash
cd ~/go1-simulator-public
export SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
```

### Команды для каждой задачи

| Задача | Сцена | Что запускается из нашего образа |
|---|---|---|
| T2 | MuJoCo Lowlevel | `t2.launch.py` — Safety Block (`go1_safety`) |
| T3 | MuJoCo Lowlevel | `t3.launch.py` — RL-политика (`go1_rl_controller`) + Safety Block |
| T4 | Gazebo Highlevel, 1 камера | `t4.launch.py` — одометрия (`go1_odometry`) |
| T5 | Gazebo Course, 5 камер | `t5.launch.py` — Nav2 (`go1_navigation`) + одометрия + ArUco (`go1_aruco`) |

T2 — блок безопасности
```bash
python3 run_local.py --task T2 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --gui --logs
```

T3 — ходьба с RL-политикой
```bash
python3 run_local.py --task T3 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --gui --logs
```

T4 — одометрия
```bash
python3 run_local.py --task T4 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --gui --logs
```

T5 — навигация, проход 1 м (как на официальной проверке)
```bash
python3 run_local.py --task T5 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --course-width 1.0 --gui --logs
```

T5 — навигация, проход 2 м (проще, для начальной отладки)
```bash
python3 run_local.py --task T5 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --course-width 2.0 --gui --logs
```

### Параметры `run_local.py`

| Параметр | Что делает |
|---|---|
| `--task T2\|T3\|T4\|T5` | Задача (обязательно) |
| `--sim-image <образ>` | Образ симулятора (берётся из `$SIM_IMAGE`) |
| `--participant-image <образ>` | Наш образ, обычно `hack_sol:dev` |
| `--sim-only` | Запустить только симулятор, без нашего контейнера |
| `--gui` / `--headless` | С окном MuJoCo/Gazebo / без окна (по умолчанию без окна) |
| `--logs` | Показывать логи обоих контейнеров в терминале |
| `--course-width 1.0\|2.0` | Ширина прохода трассы (только T5) |
| `--domain N` | Задать `ROS_DOMAIN_ID` вручную (по умолчанию выбирается сам, 100–229) |
| `--timeout N` | Сколько секунд ждать готовности симулятора (по умолчанию 90) |
| `--mount type=bind,src=...,dst=...` | Подключить каталог хоста в наш контейнер |
| `--gpus all` | Передать GPU в наш контейнер (на официальной проверке GPU **нет**) |

### Что считается успешным запуском

В логе по порядку:
1. `Simulator ready: clock + state/ready payloads`
2. `Pair started; Ctrl+C to stop`
3. `[entrypoint] task=Tx ROS_DOMAIN_ID=... RMW=rmw_cyclonedds_cpp`
4. Логи наших узлов. Пока там заглушка — `[Tx] OK: simulator is visible over ROS 2`.

### Остановка

`Ctrl+C` в терминале с `run_local.py`. В конце должно быть `Cleaned go1-local-... (exit 130)` — это нормально (130 = остановлено по Ctrl+C).

---
## Сценарии

---
### Первая настройка машины

Делается один раз. Самые долгие шаги — скачивание симулятора и сборка базового слоя (5–15 минут).
```bash
# доступ к Harbor
docker login registry.cookcloud.ru

# образ симулятора
docker pull --platform linux/amd64 registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0

# наш репозиторий
git clone <ссылка на hack_sol> ~/hack_sol
cd ~/hack_sol

# базовый слой
docker build --platform linux/amd64 -f docker/Dockerfile.base -t hack_sol-base:latest .

# финальный образ
docker build --platform linux/amd64 -f docker/Dockerfile \
  --build-arg GIT_SHA=$(git rev-parse HEAD) -t hack_sol:dev .

# проверка T1
bash tests/check_t1.sh hack_sol:dev
```

---
### Повседневный цикл: изменил код → проверил

Пересобирается только финальный образ — это быстро.
```bash
cd ~/hack_sol
docker build --platform linux/amd64 -f docker/Dockerfile \
  --build-arg GIT_SHA=$(git rev-parse HEAD) -t hack_sol:dev .
bash tests/check_t1.sh hack_sol:dev

cd ~/go1-simulator-public
python3 run_local.py --task T2 --sim-image "$SIM_IMAGE" --participant-image hack_sol:dev --gui --logs
```

---
### Разработка внутри контейнера без пересборки образа

*Самый быстрый цикл для разработки: код правится на хосте, а собирается и запускается внутри контейнера. Образ пересобирать не нужно, пока не понадобится сдавать.*

**Терминал 1** — только симулятор:
```bash
cd ~/go1-simulator-public
python3 run_local.py --task T2 --sim-only --sim-image "$SIM_IMAGE" --gui --logs
# запомните номер домена из первой строки: Run=go1-local-... domain=134 task=T2
```

**Терминал 2** — наш образ с подключённым каталогом `src/` и теми же настройками ROS 2, что выдаёт запускатель:
```bash
cd ~/hack_sol
DOMAIN=134    # номер из терминала 1
docker run --rm -it --network host \
  -e ROS_DOMAIN_ID=$DOMAIN \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -e CYCLONEDDS_URI="$(cat ~/go1-simulator-public/user_data/ros2_custom_config_setup/cyclonedds_local.xml)" \
  -e ROS_LOCALHOST_ONLY=0 \
  -v "$PWD/src:/home/ros/src_host" \
  --entrypoint bash hack_sol:dev
```

**Внутри контейнера** — собрать код из подключённого каталога и запустить:
```bash
source /opt/ros/humble/setup.bash
source /opt/unitree_ws/install/setup.bash
mkdir -p ~/dev_ws && cd ~/dev_ws
colcon build --symlink-install --base-paths ~/src_host
source install/setup.bash
ros2 launch go1_bringup t2.launch.py use_sim_time:=true
```

- Правите код на хосте в `~/hack_sol/src` — изменения сразу видны в контейнере (каталог подключён в контейнер как `/home/ros/src_host`; служебные файлы сборки вроде `*.egg-info` исключены через `.gitignore`).
- Для Python-пакетов с `--symlink-install` достаточно перезапустить `ros2 launch` (`Ctrl+C` и снова). После добавления новых файлов, узлов или изменения `setup.py` / `CMakeLists.txt` — снова `colcon build`.
- Сборка лежит в `~/dev_ws` внутри контейнера и пропадает после `exit` — это нормально.
- Перед PR всё равно пересоберите образ и проверьте полным запуском через `run_local.py` (сценарий выше).

---
### Посмотреть, что происходит в ROS 2

Открыть терминал в нашем работающем контейнере (полное имя печатает `run_local.py` в строке `Participant=...`, например `go1-local-d4362471e0db4993-participant`):
```bash
docker exec -it <имя_из_строки_Participant> bash
```

Внутри — подключить ROS 2 и смотреть:
```bash
source /opt/ros/humble/setup.bash
source /opt/unitree_ws/install/setup.bash
source /opt/solution/install/setup.bash

ros2 topic list                 # какие топики есть
ros2 topic hz /lowcmd           # частота публикации (T2: нужно ≥ 50 Гц)
ros2 topic echo /odom --once    # одно сообщение из топика
ros2 node list                  # какие узлы запущены
ros2 param get /<узел> use_sim_time
ros2 run tf2_ros tf2_echo odom trunk   # TF (T4/T5)
```

`docker exec` наследует переменные контейнера (`ROS_DOMAIN_ID` и т.д.), поэтому симулятор виден сразу.

---
### Проверить, что образ работает без интернета

На официальной проверке интернета нет. Если узел что-то скачивает при старте, это видно так:
```bash
for t in T2 T3 T4 T5; do
  timeout 60 docker run --rm --network none --entrypoint /entrypoint.sh hack_sol:dev $t
  echo "$t exit=$?"
done
# exit=124 (остановлен по таймауту) — норма: узлы работали 60 с и не упали
```

---
### Добавить зависимость (apt- или pip-пакет)

1. Добавьте пакет в `docker/Dockerfile.base`. Чтобы не пересобирать долгий слой, допишите **новый** `RUN` ниже существующих:
   ```dockerfile
   RUN apt-get update && apt-get install -y --no-install-recommends \
           ros-${ROS_DISTRO}-nav2-bringup \
       && rm -rf /var/lib/apt/lists/*
   ```
2. Пересоберите оба слоя:
   ```bash
   docker build --platform linux/amd64 -f docker/Dockerfile.base -t hack_sol-base:latest .
   docker build --platform linux/amd64 -f docker/Dockerfile -t hack_sol:dev .
   ```
3. Пакет должен ставиться **при сборке**, а не при запуске контейнера.
4. Изменения в `docker/` — через PR с ревью капитана.

---
### Опубликовать образ в Harbor и сдать

Делается с `main`, чтобы образ соответствовал коммиту.
```bash
cd ~/hack_sol
git checkout main && git pull
git tag v0.1 -m "описание версии" && git push origin v0.1

docker build --platform linux/amd64 -f docker/Dockerfile \
  --build-arg GIT_SHA=$(git rev-parse HEAD) -t hack_sol:dev .
bash tests/check_t1.sh hack_sol:dev

TEAM_NAME=<имя_команды>
IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage-${TEAM_NAME}/${TEAM_NAME}:latest
docker login registry.cookcloud.ru
docker tag hack_sol:dev "$IMAGE"
docker push "$IMAGE"
docker buildx imagetools inspect "$IMAGE"     # Digest: sha256:...

# проверка: образ скачивается по digest и проходит T1
docker pull --platform linux/amd64 "${IMAGE%:*}@sha256:<digest>"
bash tests/check_t1.sh "${IMAGE%:*}@sha256:<digest>"
```

В личный кабинет:
- ссылка на коммит: `https://github.com/<владелец>/hack_sol/commit/<полный_хеш>` (`git rev-parse HEAD`);
- команда: `docker pull --platform linux/amd64 registry.cookcloud.ru/go1-hackathon-remote-stage-<team>/<team>@sha256:<digest>`.

---
### Прибраться после аварийной остановки

Если `run_local.py` упал или терминал закрылся, контейнеры могут остаться.
```bash
docker ps -a --filter name=go1-local         # что осталось
docker rm -f $(docker ps -aq --filter name=go1-local)
```

---
## Частые ошибки

| Ошибка | Причина и решение |
|---|---|
| `permission denied while trying to connect to the Docker daemon socket` | Пользователь не в группе `docker`: `sudo usermod -aG docker $USER` и перелогиниться |
| `unauthorized` / `denied` при `pull` / `push` | Не выполнен `docker login registry.cookcloud.ru` или нет прав на проект |
| `requires linux/amd64` от `run_local.py` | Образ собран без `--platform linux/amd64` |
| `No such image` от `run_local.py` | Образ не скачан или не собран (`--pull never`: сам `run_local.py` ничего не скачивает) |
| `Participant ... exited unexpectedly` | Наш контейнер упал. Причина — в последних 40 строках лога, которые печатает `run_local.py` |
| `Pair started` есть, а `OK` от заглушки нет | Контейнер не видит симулятор: проверьте, что `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI` нигде не переопределены |
| `Readiness timeout` | Симулятор медленно стартует: добавьте `--timeout 180` |
| Ошибка сборки `Could not find a package configuration file provided by "..."` | Не хватает системного пакета ROS: добавьте `ros-humble-<пакет-через-дефисы>` в `Dockerfile.base` |
| `no space left on device` | Закончилось место: `docker system df`, затем `docker system prune` |
| Изменения в коде не попали в образ | Не пересобран `hack_sol:dev` или запущен старый тег. Пересоберите и проверьте `docker images` (колонка CREATED) |
| Сборка долгая, хотя менялся только код | Изменён `Dockerfile.base` или файл, который копируется до тяжёлых шагов. Код меняйте в `src/`, зависимости — новым `RUN` внизу `Dockerfile.base` |
| `Permission denied` при записи внутри контейнера | Контейнер работает от `ros`, писать можно в `/home/ros` и `/tmp` |
