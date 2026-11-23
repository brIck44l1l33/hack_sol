# Установка и запуск контроллера Go1 T3

Контроллер на базе RL-модели, обученной в isaaclab.

## Применение

В deploy должны быть `raw_action_clip: .inf`, `max_delta_rad: 0.08726646259971647`
и `float_guard_rad: 1.0e-06`. Веса и конфиг относятся к одному предоставленному экспорту.

Пересоберите финальный образ своим текущим Dockerfile:

```bash
cd ~/hack_sol
docker build --network=host --platform linux/amd64 \
  -f docker/Dockerfile \
  --build-arg GIT_SHA="$(git rev-parse HEAD)" \
  -t hack_sol:dev .
```

Пересборка базового слоя для этого обновления не требуется. Поле
`preferred_speed_mps` в вашем `ping` остаётся таким, каким вы его настроили.
Для официального T3 оно должно быть от 0.1 до 0.6; запас обучения 0.7 м/с не
увеличивает разрешённую зачётную скорость. В архиве `ping` не редактируется.

## Визуальная проверка

Из репозитория организаторов:

```bash
cd ~/go1-simulator-public
python3 run_local.py --task T3 \
  --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 \
  --participant-image hack_sol:dev --gui --logs
```

В логе контроллера ожидаются `CPU policy ready` и фазы `standing`, `policy`.
Сообщение `Waiting for valid, fresh /lowstate and Safety /lowcmd` означает, что
не поступает один из двух обязательных потоков. Убедитесь, что T3 launch запускает
оба узла, и не поднимайте второй Safety Block вручную.

Для ручной команды во втором терминале:

```bash
docker ps --format 'table {{.Names}}\t{{.Image}}'
docker exec -it ИМЯ_КОНТЕЙНЕРА_SIM bash
```

В shell контейнера симулятора текущего запуска:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.6, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

Для остановки завершите эту публикацию через Ctrl+C и отправьте нулевую скорость:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

Один Ctrl+C сохраняет последнюю ненулевую команду: `command_timeout_s` по умолчанию 0.

## Проверки без ROS

В Python-окружении с `numpy`, `PyYAML`, `onnxruntime==1.22.1`, `mujoco==3.3.7`,
`pytest` и `onnx`, из корня решения:

```bash
python3 -m pytest -q src/go1_rl_controller/test
python3 tests/check_go1_t3_mujoco.py --speed 0.3 --output /tmp/probe_030.json
python3 tests/check_go1_t3_mujoco.py --speed 0.6 --output /tmp/probe_060.json
```

Успешные прямые прогоны и все тесты описаны в README пакета. Они не заменяют
полный запуск через ROS/DDS и Judge. Фактическая скорость может отличаться от
заданной; результаты содержат пройденное расстояние и время.
