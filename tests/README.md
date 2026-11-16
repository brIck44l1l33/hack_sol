# tests

| Файл | Что проверяет |
|---|---|
| `check_t1.sh` | Требования T1 к образу: `linux/amd64`, не-root `USER`, `/entrypoint.sh ping` без сети за < 10 с, ровно один корректный JSON в stdout, поля и типы протокола, `preferred_speed_mps` в 0,1–0,6 при T3 |

```bash
bash tests/check_t1.sh <образ>
```

Скрипт вызывает `ping` так же, как это делает инфраструктура организаторов: `docker run --entrypoint /entrypoint.sh <образ> ping`, дополнительно с `--network none`.
