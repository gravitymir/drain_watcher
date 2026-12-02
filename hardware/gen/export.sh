#!/bin/sh
# Выходные файлы для заказа одной командой, без KiCad: BOM и карта выводов (outputs.py),
# гербера, сверловка, pos.csv, PDF платы и схемы, архив (export.py). Python - обычный,
# pcbnew и kicad-cli заменяет kroute (KROUTE_DIR, по умолчанию ../../autorouter).
# Неразведённую плату не выгружает (гербера без дорожек ушли бы на завод); FORCE=1 -
# выгрузить всё равно (например, посмотреть PDF расстановки до разводки).
cd "$(dirname "$0")/.."
KR="${KROUTE_DIR:-$(cd ../../autorouter 2>/dev/null && pwd)}"
[ -f "$KR/python/kroute_cli.py" ] || { echo "нет kroute: задайте KROUTE_DIR"; exit 1; }
export PYTHONPATH="$KR/python" PYTHONUTF8=1
PY="${PYTHON:-python}"
if [ "${FORCE:-0}" != 1 ]; then
    BAD=$("$PY" gen/conn.py drain_watcher.kicad_pcb | sed -n 's/^несвязных цепей: *//p')
    if [ "$BAD" != 0 ]; then
        echo "плата не разведена (несвязных цепей: ${BAD:-?}) - выгрузка отменена; FORCE=1 - выгрузить всё равно"
        exit 1
    fi
fi
"$PY" gen/outputs.py drain_watcher.kicad_pcb
"$PY" gen/export.py .
