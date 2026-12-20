#!/bin/bash
# 货舱全流程回归：把 MultiPlan 拷到临时目录跑一遍，生成产物指纹，与基线比对。
#
# 用法（任意目录）：
#   tests/regression/regress.sh <方案.json> <输出指纹.json> [基线指纹.json]
# 环境变量：PYTHON（默认 python）、WORK（临时目录，默认 mktemp）
# 不给基线时只生成指纹，可作为以后的基线。
set -euo pipefail
SRC="$(cd "$(dirname "$0")/../.." && pwd)"
SCHEME="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"; OUT="$2"; BASE="${3:-}"
PY="${PYTHON:-python}"
WORK="${WORK:-$(mktemp -d)}"; D="$WORK/MultiPlan"; mkdir -p "$D"
rsync -a --exclude /engine_room --exclude __pycache__ --exclude data/cabin_runs --exclude data/engine_room_runs "$SRC/" "$D/"
ln -s "$SRC/engine_room" "$D/engine_room"
cp "$SCHEME" "$D/base_scheme.json"
cd "$D"; touch .run_start
"$PY" -m tests.regression.run_headless base_scheme.json --clip-to-hull > run.log 2>&1 || true
grep -E "^\[(pre|gen) (FAILED|done)" run.log || true
"$PY" tests/regression/snapshot.py "$D" .run_start "$OUT" | tail -1
if [ -n "$BASE" ]; then "$PY" tests/regression/compare.py "$BASE" "$OUT"; fi
