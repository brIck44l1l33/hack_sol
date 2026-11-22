# Установка и запуск контроллера Go1 T3

Архив обновления содержит файлы относительно корня `hack_sol`. Он добавляет пакет
`src/go1_rl_controller`, веса, конфигурации и тесты; обновляет T3 launch, зависимости
Docker, `ping` и документацию. Исходники `go1_safety` не меняются.

## Применение

Распакуйте архив в корень рабочей копии `hack_sol`. Если Git показывает локальные
изменения в затрагиваемых файлах, предварительно сохраните их в коммите или отдельной
копии. Затем из корня решения пересоберите финальный образ:

```bash
docker build --platform linux/amd64 -f docker/Dockerfile -t hack_sol:dev .
docker run --rm --network none hack_sol:dev ping
bash tests/check_t1.sh hack_sol:dev
```

Ожидаемый `ping`:

```json
{"protocol_version":"1.0","supported_tasks":["T2","T3"],"self_trained_rl":true,"preferred_speed_mps":0.3}
```

Если базового образа ещё нет, перед финальной сборкой выполните:

```bash
docker build --platform linux/amd64 -f docker/Dockerfile.base -t hack_sol-base:latest .
```

## Симулятор организаторов

Из каталога `go1-simulator-public`, где уже настроен запуск симуляции:

```bash
python3 run_local.py --task T3 \
  --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 \
  --participant-image hack_sol:dev --gui --logs
```

Запускатель подключит два контейнера к одному DDS-домену. В логе участника должны
появиться `CPU policy ready`, затем фазы `standing` и `policy`, а также запуск
`go1_safety`. В режиме T3 заглушка больше не используется.

Локальная публичная симуляция не заменяет Judge и может не публиковать `/cmd_vel`.
Контроллер до первой команды использует нулевую скорость. Чтобы запросить движение,
откройте shell в контейнере **симулятора текущего запуска**:

```bash
docker ps
docker exec -it <имя-контейнера-sim> bash
```

В этом shell окружение ROS/DDS уже соответствует текущему запуску:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.3, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

Остановить команду:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

Перед нулевой командой завершите предыдущий `topic pub` через Ctrl+C.
По умолчанию контроллер сохраняет последнюю `/cmd_vel`, поскольку ТЗ не задаёт
обязательную частоту этого топика. Для ручных экспериментов можно установить
`command_timeout_s: 0.5` в `config/controller.yaml` и пересобрать образ.

## Запуск в уже настроенном ROS workspace

В совместимом окружении ROS 2 Humble, где доступны `unitree_go`, MuJoCo и ONNX Runtime:

```bash
colcon build --symlink-install --packages-select go1_rl_controller go1_safety go1_bringup
source install/setup.bash
ros2 launch go1_bringup t3.launch.py use_sim_time:=true
```

Симулятор запускается отдельно. Полный T3 launch включает Safety Block.
`ros2 launch go1_rl_controller controller.launch.py` запускает только контроллер
и пригоден, когда Safety Block уже работает.

Пути к другой паре экспорт/конфигурация передаются вместе:

```bash
ros2 launch go1_bringup t3.launch.py \
  model_path:=/absolute/path/policy.onnx \
  deploy_config_path:=/absolute/path/deploy.yaml
```

## Выполненная проверка

Проверены 23 автоматических теста и сборка Python wheel с весами и конфигурациями.
Прямой прогон MuJoCo 3.3.7 использует код контроллера и проверки существующего Safety
Block, но обходится без ROS/DDS. При скорости команды 0,3 м/с робот прошёл 3,0001 м
за 31,292 с симуляционного времени. Отклонений по самоколлизиям и моментам не было;
минимальная высота корпуса — 0,2666 м. Это один детерминированный прогон из
эталонного home, а не оценка успешности 10 судейских эпизодов.

Полный Docker build, ROS 2 transport и Judge в среде разработки не запускались:
здесь отсутствуют Docker и ROS 2. После сборки образа на вашем компьютере нужно
проверить полный запуск T3. Результат прямого прогона сохранён в
`training/go1_t3/validation/mujoco_probe.json`.

Повторение проверок из корня решения:

```bash
python3 -m pytest -q src/go1_rl_controller/test
python3 tests/check_go1_t3_mujoco.py --speed 0.3 --output /tmp/go1_t3_probe.json
```

Для тестов нужны `pytest`, `numpy`, `PyYAML`, `onnxruntime`, `mujoco==3.3.7`;
`onnx` нужен для дополнительной независимой проверки сети через NumPy.

Флаг `self_trained_rl=true` отражает происхождение присланной политики.
Для подтверждения дополнительных баллов организаторам ещё потребуются журналы
обучения из `test_model` — в этот архив TensorBoard-журналы не предоставлялись.
