#!/usr/bin/env python3
"""Выходные файлы платы: гербера, сверловка, pos.csv, PDF и архив для завода.

    python gen/export.py hardware

Всё делает kroute (без KiCad) по ключам kicad-cli; здесь только один и тот же
набор ключей для всех плат, чтобы у плат сходились имена файлов и настройки.
Запуск со всеми выходными файлами: sh gen/export.sh
"""
import glob
import math
import re
import os
import shutil
import subprocess
import sys
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicadenv

LAYERS = ("F.Cu,B.Cu,F.Paste,B.Paste,"
          "F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts")      # плата 2-слойная


def run(*args):
    """Аргументы kicad-cli; делает kroute (python/kroute_cli.py, PYTHONPATH=<kroute>/python)."""
    from kroute_cli import run as kroute_run
    return kroute_run(*args)


# JLCPCB разбирает CPL по именам колонок и родные заголовки KiCad не понимает -
# файл отвергается целиком ("Failed processing the CPL file"). Переименовываем.
CPLHDR = {"Ref": "Designator", "PosX": "Mid X", "PosY": "Mid Y",
          "Rot": "Rotation", "Side": "Layer"}


# Поправка CPL под библиотеку JLCPCB - по футпринту, а не по обозначению (обозначения
# меняются при перенумерации, футпринт - нет). Их детали собраны из посадочных мест
# EasyEDA: у них другие начало координат и нулевой поворот. Правка только в CPL - на
# плате и в схеме ничего не меняется.
# футпринт: (добавка к повороту, сдвиг x, сдвиг y) - сдвиг в мм в системе самой детали
# (до её поворота, y вверх). Подобрано по gen/jlc_check.py: пады JLCPCB совпадают с
# нашими по номерам. JST PH: у KiCad начало - вывод 1, у EasyEDA - середина ряда; у S2B
# и S5B у EasyEDA ещё и вывод 1 с другого конца. Кнопки 5.1x5.1 - без правки: пады
# совпадают при повороте 0, нумерация у EasyEDA своя (поворот на 90 замкнул бы кнопку).
# Детали без номера LCSC (STM32, TCAN332, USBLC6, MAX98357A ...) не сверены.
FP_FIX = {
    "JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal": (180, 1.0, 0.0),
    "JST_PH_S3B-PH-K_1x03_P2.00mm_Horizontal": (0, 2.0, 0.0),
    "JST_PH_S4B-PH-K_1x04_P2.00mm_Horizontal": (0, 3.0, 0.0),
    "JST_PH_S5B-PH-K_1x05_P2.00mm_Horizontal": (180, 4.0, 0.0),
    "USB_C_Receptacle_HRO_TYPE-C-31-M-12": (0, 0.0, 1.53),
    "ESP32-S3-WROOM-1": (0, 0.0, -3.56),     # у EasyEDA центр по падам, у KiCad - по корпусу с антенной
    "MSOP-10_3x3mm_P0.5mm": (270, 0.0, 0.0),
    "SOT-23": (180, 0.0, 0.0),
    "SOT-23-5": (270, 0.0, 0.0),
    "InvenSense_ICS-43434-6_3.5x2.65mm": (270, 0.0, 0.075),
    # ядро шины и усилитель - повороты как у fcan_internal/lib/gen/export.py (проверены заказами)
    "LQFP-48_7x7mm_P0.5mm": (270, 0.0, 0.0),
    "SOT-23-8": (180, 0.0, 0.0),
    "SOT-23-6": (270, 0.0, 0.0),
    "TQFN-16-1EP_3x3mm_P0.5mm_EP1.6x1.6mm": (270, 0.0, 0.0),
    "CP_EIA-3528-21_Kemet-B": (180, 0.0, 0.0),   # тантал: без поправки плюс и минус меняются местами
}
# По номиналу - сильнее, чем по футпринту: тот же корпус KiCad у разных деталей JLCPCB
# нарисован по-разному (как у fcan_internal).
VALUE_FIX = {
    "AP2210K-3.3": (180, 0.0, 0.0),   # у TLV75733 в том же SOT-23-5 - 270
    "LED yellow": (180, 0.0, 0.0),    # без поправки катод и анод меняются местами
}


def jlc_cpl(path):
    import csv
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = list(csv.reader(f))
    if not rows:
        return
    hdr = rows[0]
    rows[0] = [CPLHDR.get(c, c) for c in hdr]
    ir = rows[0].index("Rotation")
    ix, iy = rows[0].index("Mid X"), rows[0].index("Mid Y")
    ip, iv = rows[0].index("Package"), rows[0].index("Val")
    fixed = []
    for r in rows[1:]:
        fx = VALUE_FIX.get(r[iv]) or FP_FIX.get(r[ip])
        if not fx:
            continue
        add, dx, dy = fx
        a = math.radians(float(r[ir]))                 # поворот детали (CPL: y вверх, против часовой)
        r[ix] = "%.6f" % (float(r[ix]) + dx * math.cos(a) - dy * math.sin(a))
        r[iy] = "%.6f" % (float(r[iy]) + dx * math.sin(a) + dy * math.cos(a))
        r[ir] = "%.6f" % ((float(r[ir]) + add) % 360.0)
        fixed.append(r[0])
    with open(path, "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows(rows)
    if fixed:
        print("CPL поправлен под JLCPCB: %s" % ", ".join(fixed))


# Отметки времени в выходных файлах: от выгрузки к выгрузке меняются только они. Если файл
# отличается от прежнего лишь ими - остаётся прежний (git не видит "изменений" без изменений).
_STAMP = re.compile(rb"(CreationDate[^\r\n]*|Created by[^\r\n]*|DRILL file[^\r\n]*"
                    rb"|/(?:CreationDate|ModDate) *\([^)]*\)|/ID *\[[^\]]*\])")


def _snapshot(paths):
    return {p: open(p, "rb").read() for p in paths if os.path.exists(p)}


def _keep_if_only_stamps(old):
    """Вернуть прежнее содержимое файлам, у которых новое отличается только отметками времени."""
    kept = 0
    for p, data in old.items():
        if os.path.exists(p):
            new = open(p, "rb").read()
            if new != data and _STAMP.sub(b"", new) == _STAMP.sub(b"", data):
                open(p, "wb").write(data)
                kept += 1
    return kept


def main(out):
    out = os.path.abspath(out)
    name = "drain_watcher"
    pcb = os.path.join(out, name + ".kicad_pcb")
    sch = os.path.join(out, name + ".kicad_sch")
    gerb = os.path.join(out, "gerbers")
    if not os.path.exists(pcb):
        raise SystemExit("нет платы: %s" % pcb)

    pdfs = [os.path.join(out, f) for f in ("top.pdf", "bot.pdf", "sch.pdf")]
    old = _snapshot(glob.glob(os.path.join(gerb, "*")) + pdfs)
    # Сначала во временную папку: если экспорт упадёт, прежние гербера останутся.
    new = gerb + ".new"
    shutil.rmtree(new, ignore_errors=True)
    os.makedirs(new)
    run("pcb", "export", "gerbers", "--layers", LAYERS, "-o", new, pcb)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-separate-th",
        "--excellon-units", "mm", "-o", new, pcb)
    if not os.listdir(new):
        raise SystemExit("экспорт герберов ничего не дал - прежние оставлены: %s" % gerb)
    shutil.rmtree(gerb, ignore_errors=True)
    os.replace(new, gerb)
    print("гербера:", len(os.listdir(gerb)), "файлов")
    _keep_if_only_stamps(old)

    # архив - одинаковый при одинаковых файлах: порядок по имени, дата внутри постоянная
    zpath = os.path.join(out, name + "_gerbers.zip")
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(gerb)):
            zi = zipfile.ZipInfo(f, date_time=(2026, 1, 1, 0, 0, 0))
            zi.compress_type = zipfile.ZIP_DEFLATED
            z.writestr(zi, open(os.path.join(gerb, f), "rb").read())
    print("архив:", os.path.basename(zpath))

    pos = os.path.join(out, "pos.csv")
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both",
        "-o", pos, pcb)
    jlc_cpl(pos)
    run("pcb", "export", "pdf", "--layers", "F.Cu,F.Silkscreen,Edge.Cuts",
        "-o", os.path.join(out, "top.pdf"), pcb)
    run("pcb", "export", "pdf", "--layers", "B.Cu,B.Silkscreen,Edge.Cuts",
        "-o", os.path.join(out, "bot.pdf"), pcb)
    if os.path.exists(sch):
        run("sch", "export", "pdf", "-o", os.path.join(out, "sch.pdf"), sch)
    _keep_if_only_stamps({p: d for p, d in old.items() if p in pdfs})
    print("pos.csv / top.pdf / bot.pdf / sch.pdf ->", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ".")
