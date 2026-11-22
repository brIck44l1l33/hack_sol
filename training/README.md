# Go1 T3: материалы предоставленной политики

`params/env.yaml`, `params/agent.yaml`, `params/deploy.yaml` и `velocity_env_cfg.py`
сохранены из файлов пользователя без изменений. Исходники обучения доступны в ветке
`go1_modifications`: https://github.com/pavelmino44/unitree_rl_lab/tree/go1_modifications.

Веса: `../../src/go1_rl_controller/models/policy.onnx` и `policy.pt`.
Параметры инференса: `../../src/go1_rl_controller/config/deploy.yaml`.
ONNX уже включает обученную нормализацию; повторная нормализация не нужна.

Архив не содержит TensorBoard-журналов и исходного `model_*.pt`. Для подтверждения
самостоятельного обучения организаторам добавьте журналы из той же папки обучения
или ссылку на соответствующий GitHub Release. Это не требуется для инференса.

`validation/mujoco_probe.json` содержит прямой прогон MuJoCo без ROS/DDS и приватного
Judge. Это проверка интеграции, а не журнал обучения.
