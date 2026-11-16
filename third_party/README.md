# third_party — внешние пакеты

Внешние ROS-пакеты, закреплённые на конкретный коммит, например через git submodule.

Обязательная зависимость по ТЗ: пакет сообщений **`unitree_go`** (`unitree_go/msg/LowCmd`, `LowState`, `MotorCmd`, `MotorState`). Это типы Go2 из репозитория `unitree_ros2`, путь `cyclonedds_ws/src/unitree/unitree_go`; в массиве `motor_cmd` 20 элементов. Симулятор использует именно их, поэтому типы в образе решения должны совпадать.
