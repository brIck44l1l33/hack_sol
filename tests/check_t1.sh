#!/usr/bin/env bash
# Локальная проверка требований T1 для образа команды.
# Использование: bash check_t1.sh <image>   (например, go1-solution:dev или registry...@sha256:...)
# Проверяет: linux/amd64, не-root USER, /entrypoint.sh, ping без сети за < 10 с, формат JSON.
set -uo pipefail
IMAGE="${1:?usage: check_t1.sh <image>}"
FAIL=0
ok()  { echo "  OK   $*"; }
bad() { echo "  FAIL $*"; FAIL=1; }

echo "== $IMAGE"

PLATFORM=$(docker image inspect "$IMAGE" --format '{{.Os}}/{{.Architecture}}' 2>/dev/null) \
  || { echo "  FAIL образ не найден локально (docker pull?)"; exit 1; }
[[ "$PLATFORM" == "linux/amd64" ]] && ok "платформа $PLATFORM" || bad "платформа $PLATFORM, нужна linux/amd64"

USER_CFG=$(docker image inspect "$IMAGE" --format '{{.Config.User}}')
if [[ -z "$USER_CFG" || "$USER_CFG" == "root" || "$USER_CFG" == "0" || "$USER_CFG" == 0:* ]]; then
  bad "USER в образе = '${USER_CFG:-<пусто, значит root>}' — нужен не-root пользователь"
else
  ok "USER=$USER_CFG"
fi

# ping так же, как его вызывает инфраструктура: --entrypoint /entrypoint.sh, плюс без сети.
OUT=$(mktemp); ERR=$(mktemp)
START=$(date +%s.%N)
docker run --rm --network none --platform linux/amd64 \
  --entrypoint /entrypoint.sh "$IMAGE" ping >"$OUT" 2>"$ERR"
CODE=$?
END=$(date +%s.%N)
ELAPSED=$(python3 -c "print(round($END-$START,2))")

[[ $CODE -eq 0 ]] && ok "ping exit code 0" || bad "ping exit code $CODE (stderr: $(head -c 300 "$ERR"))"
python3 -c "import sys; sys.exit(0 if $ELAPSED < 10 else 1)" \
  && ok "ping за ${ELAPSED} с (включая старт контейнера)" || bad "ping за ${ELAPSED} с — лимит 10 с"

python3 - "$OUT" <<'PY' || FAIL=1
import json, sys
raw = open(sys.argv[1], encoding="utf-8").read()
def bad(msg): print("  FAIL", msg); sys.exit(1)
try:
    obj, end = json.JSONDecoder().raw_decode(raw.strip())
except Exception as e:
    bad(f"stdout не JSON: {e}; stdout={raw[:200]!r}")
if raw.strip()[end:].strip():
    bad(f"в stdout есть лишний текст после JSON: {raw.strip()[end:][:100]!r}")
if not isinstance(obj, dict):
    bad("JSON должен быть объектом")
if obj.get("protocol_version") != "1.0":
    bad('protocol_version должен быть строкой "1.0"')
tasks = obj.get("supported_tasks")
if not isinstance(tasks, list) or not all(t in ("T2", "T3", "T4", "T5") for t in tasks):
    bad("supported_tasks: массив из T2..T5 (латинская T)")
if not isinstance(obj.get("self_trained_rl"), bool):
    bad("self_trained_rl должен быть boolean")
sp = obj.get("preferred_speed_mps", "missing")
if sp == "missing":
    bad("нет поля preferred_speed_mps")
if "T3" in tasks:
    if isinstance(sp, bool) or not isinstance(sp, (int, float)) or not (0.1 <= sp <= 0.6):
        bad("при T3 preferred_speed_mps должен быть числом 0.1..0.6")
elif sp is not None:
    print("  WARN preferred_speed_mps лучше null, если T3 не реализовано")
print(f"  OK   JSON: {json.dumps(obj, ensure_ascii=False)}")
PY

rm -f "$OUT" "$ERR"
echo
[[ $FAIL -eq 0 ]] && echo "T1 локально: ПРОЙДЕНО" || echo "T1 локально: ЕСТЬ ОШИБКИ"
exit $FAIL
