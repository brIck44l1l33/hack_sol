## Что сделано

<!-- Кратко: что изменено и зачем. Ссылка на issue: Closes #... -->

## Задание

- [ ] T1  - [ ] T2  - [ ] T3  - [ ] T4  - [ ] T5  - [ ] инфраструктура

## Чек-лист

- [ ] `bash tests/check_t1.sh <образ>` проходит
- [ ] `supported_tasks` / `preferred_speed_mps` в `ping` актуальны
- [ ] Во всех узлах `use_sim_time:=true`
- [ ] Не переопределяю `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, `CYCLONEDDS_URI`
- [ ] Нет зависимости от `/odom/ground_truth` и других приватных данных
- [ ] Прогнал локально: `python3 run_local.py --task Tx --participant-image ...`
- [ ] Обновил README пакета, если менялись интерфейсы

## Как проверял

<!-- Сценарий, трасса (w10/w20), результаты: частота, RPE, сколько эпизодов прошло и т.п. -->
