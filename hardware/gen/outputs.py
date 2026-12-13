#!/usr/bin/env python3
"""BOM + карта выводов гребёнок из готовой платы."""
import sys, os, csv, json, re
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicadenv

kicadenv.quiet()
import pcbnew

path = sys.argv[1]
out = os.path.dirname(path)
name = os.path.splitext(os.path.basename(path))[0]
b = pcbnew.LoadBoard(path)

rows = defaultdict(list)
dnp = set()        # паяются вручную: завод не ставит
tht = {}
# Разъёмы, которые завод впаивает сам (выводные, тариф Standard PCBA): футпринт -> деталь.
# Номер LCSC - в LCSC_ANY: без него JLCPCB считает деталь не выбранной и не ставит.
CONN_FP = {
    "JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal": "S2B-PH-K-S",
    "JST_PH_S3B-PH-K_1x03_P2.00mm_Horizontal": "S3B-PH-K-S",
    "JST_PH_S4B-PH-K_1x04_P2.00mm_Horizontal": "S4B-PH-K-S",
    "JST_PH_S5B-PH-K_1x05_P2.00mm_Horizontal": "S5B-PH-K-S",
    "Molex_PicoBlade_53398-0271_1x02-1MP_P1.25mm_Vertical": "53398-0271",
}
for fp in b.GetFootprints():
    ref = fp.GetReference()
    if ref.startswith("REF") or not ref:
        continue
    pads = list(fp.Pads())
    if fp.GetAttributes() & pcbnew.FP_EXCLUDE_FROM_BOM:
        continue        # отверстия под провода и т.п. - деталью не являются
    if not pads or all(p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH for p in pads):
        continue        # крепёжные отверстия: паять нечего, в BOM для сборки не нужны
    fid = "%s:%s" % (fp.GetFPID().GetLibNickname(), fp.GetFPID().GetLibItemName())
    if fp.GetAttributes() & pcbnew.FP_DNP:
        dnp.add(ref)
    # у разъёмов "номинал" - название группы (UART0, I2C...), а деталь определяет футпринт
    rows[(CONN_FP.get(fid.split(":")[-1], fp.GetValue()), fid)].append(ref)
    # Выводные детали (гребёнки) в SMT-монтаж не идут - помечаем, чтобы не советовать
    # для них номер LCSC как для устанавливаемой автоматом.
    if all(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in pads):
        tht[fp.GetValue()] = True

# Номера LCSC из списка Basic Parts JLCPCB. Ключ - номинал вместе с футпринтом:
# 100nF в 0402 и в 0603 это разные детали с разными номерами.
LCSC = {
    ("100nF", "C_0603_1608Metric"): "C14663",    # Yageo CC0603KRX7R9BB104, 50 В
    ("1uF", "C_0603_1608Metric"): "C15849",      # Samsung CL10A105KB8NNNC, 50 В
    ("10uF", "C_0805_2012Metric"): "C15850",     # Samsung CL21A106KAYNNNE, 25 В
    ("10k", "R_0603_1608Metric"): "C25804",      # Uniroyal 0603WAF1002T5E, 1%
    ("100k", "R_0603_1608Metric"): "C25803",     # Uniroyal 0603WAF1003T5E, 1%
    ("4.7k", "R_0603_1608Metric"): "C23162",     # Uniroyal 0603WAF4701T5E, 1%
    ("1k", "R_0603_1608Metric"): "C21190",       # Uniroyal 0603WAF1001T5E, 1%
    ("5.1k", "R_0603_1608Metric"): "C23186",     # Uniroyal 0603WAF5101T5E, 1%
    ("10R", "R_0603_1608Metric"): "C22859",      # Uniroyal 0603WAF100JT5E
    ("10k", "R_1206_3216Metric"): "C17902",      # Uniroyal 1206W4F1002T5E, 200 В
    ("22uF", "C_0805_2012Metric"): "C45783",     # Samsung CL21A226MAQNNNE, 25 В
    ("100uF", "CP_EIA-3528-21_Kemet-B"): "C600583",  # KEMET T520B107M010ATE070, полимер 10 В, Extended
    # ядро шины - номера как у Volt-Node (fcan_internal/lib/gen/outputs.py, проверены заказом)
    ("100nF", "C_0402_1005Metric"): "C1525",     # Samsung CL05B104KO5NNNC, 16 В
    ("1uF", "C_0402_1005Metric"): "C52923",      # Samsung CL05A105KA5NQNC, 25 В, X5R
    ("33pF", "C_0402_1005Metric"): "C1562",      # FH 0402CG330J500NT, 50 В, C0G
    ("100pF", "C_0402_1005Metric"): "C1546",     # FH 0402CG101J500NT, 50 В, C0G
    ("4.7uF", "C_0805_2012Metric"): "C1779",     # Samsung CL21A475KAQNNNE, 25 В
    ("10k", "R_0402_1005Metric"): "C25744",      # Uniroyal 0402WGF1002TCE, 1%
    ("1k", "R_0402_1005Metric"): "C11702",       # Uniroyal 0402WGF1001TCE, 1%
    ("5.1k", "R_0402_1005Metric"): "C25905",     # Uniroyal 0402WGF5101TCE, 1%
    ("220R", "R_0402_1005Metric"): "C25091",     # Uniroyal 0402WGF2200TCE, 1%
    ("120R", "R_0603_1608Metric"): "C22787",     # Uniroyal 0603WAF1200T5E, 1% - терминатор CAN
    ("SS34", "D_SMA"): "C8678",                  # MDD SS34, 3 А 40 В, Basic - диодное ИЛИ 5V
    ("LED yellow", "LED_0805_2012Metric"): "C2296",  # KENTO KT-0805Y, жёлтый, Basic
}
ALT = {
    "ESP32-S3-WROOM-1-N16R8": "подойдёт любой ESP32-S3-WROOM-1 (N8, N8R2, N16R8): IO35-IO37 на плате не заняты",
    "SS24FL": "любой Шоттки 40 В 2 А в SOD-123F (DSS24 C84630, SK24WA)",
    "ICS-43434": "на LCSC 5957 шт. (2026-12-06); если склада не хватит - не ставить и паять вручную",
}
LCSC_ANY = {
    "ESP32-S3-WROOM-1-N16R8": "C2913202",
    "INA228AIDGSR": "C2887910",
    "TLV75733PDBVR": "C485517",
    "SS24FL": "C894433",    # onsemi, Шоттки 2 А 40 В, SOD-123F (SOD-123FL)
    "ICS-43434": "C5656610",  # TDK, LGA-6, I2S MEMS
    "MLT-5020": "C94598",     # Huaneng, пищалка электромагнитная 5x5 мм, 4 кГц
    "AO3400A": "C20917",      # N-MOSFET SOT-23, Basic
    "1N4148WS": "C2128",      # SOD-323, Basic
    "USB-C": "C165948",
    "S2B-PH-K-S": "C173752",  # JST PH 2.0, 2 конт., боковой (S2B-PH-K-S(LF)(SN)), Extended
    "S3B-PH-K-S": "C157929",  # JST PH 2.0, 3 конт., боковой (S3B-PH-K-S(LF)(SN))
    "S4B-PH-K-S": "C157926",  # JST PH 2.0, 4 конт., боковой (S4B-PH-K-S(LF)(SN))
    "S5B-PH-K-S": "C157923",  # JST PH 2.0, 5 конт., боковой (S5B-PH-K-S(LF)(SN))
    "53398-0271": "C122410",  # Molex PicoBlade (MX1.25), 2 конт., вертикальный SMD, Extended
    "SMF24CA": "C3035829",  # PAKER, двунаправленный, SOD-123FL
    "SMF24A": "C3035828",   # PAKER, однонаправленный, SOD-123FL
    # XKB TS-1187A-B-A-B: корпус 5.1x5.1
    "BOOT": "C318884",
    "RESET": "C318884",
    "BOOT/RESET": "C318884",
    # ядро шины (как у Volt-Node) и усилитель (как у Voice-Unit)
    "STM32G0B1CBT6": "C2847904",  # LQFP-48 7x7, 2x FDCAN
    "TCAN332G": "C2671083",       # TI TCAN332GDCNT, SOT-23-8, CAN FD 5 Мбит/с
    "AP2210K-3.3": "C176959",     # SOT-23-5, 300 мА
    "USBLC6-2SC6": "C7519",       # ST, SOT-23-6, ESD-защита USB
    "XL-1615RGBC": "C965840",     # Xinglight XL-1615RGBC-RF, RGB 1.6x1.5, общий анод
    "8MHz": "C115962",            # YXC X50328MSB2GI, SMD-5032 2 пада, CL 20 пФ
    "MAX98357A": "C910544",       # Analog Devices MAX98357AETE+T, TQFN-16 3x3
}
with open(os.path.join(out, "BOM.csv"), "w", newline="") as f:
    w = csv.writer(f)
    # Имена колонок - те, что ждёт JLCPCB (Comment / Designator / Footprint /
    # LCSC Part #); свои Qty и примечание идут следом, лишние колонки он игнорирует.
    w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "Qty", "Note"])
    # Пассивку берут по номиналу и типоразмеру, а активной детали нужен конкретный
    # номер - советовать для неё "подобрать по номиналу" бессмысленно.
    passive = re.compile(r"^[\d.]+\s*(?:[pnuµmk]?[FRH]|R|k|M|Ohm)\b|^0R$|^LED$", re.I)
    # Одинаковые детали сводим в одну строку по номеру LCSC. У кнопок "номинал" -
    # это функция (RESET / BOOT0), а деталь одна: две строки на один номер
    # JLCPCB помечает как "multiple lines matched to the same part".
    merged = defaultdict(list)
    for (val, fid), refs in rows.items():
        code = LCSC.get((val, fid.split(":")[-1])) or LCSC_ANY.get(val, "")
        merged[(code, fid) if code else (val, fid)].append((val, refs))
    for (_k, fid), group in sorted(merged.items(), key=lambda kv: (kv[0][1], kv[0][0])):
        val0 = group[0][0]
        val = "/".join(sorted({v for v, _ in group}))
        refs = [r for _, rr in group for r in rr]
        code = LCSC.get((val0, fid.split(":")[-1])) or LCSC_ANY.get(val0, "")
        if set(refs) <= dnp:
            code = ""
            note = "DNP: на заводе не ставить - паяется вручную"
            if val0.startswith("INA228"):
                note += " (в продаже нет: переставить с модуля Adafruit 5832, DigiKey 1528-5832-ND - тот же VSSOP-10)"
        elif code:
            note = "проверить наличие на складе"
            if val0 in ALT:
                note += "; " + ALT[val0]
        elif tht.get(val0):
            note = "выводная: в SMT-монтаж не идёт, паяется отдельно"
            if val0 == "I2C":
                note += "; гребёнка 1x5 шаг 2.54 мм или провода к контроллеру"
            if val0 == "SHUNT/BAT":
                note += "; клемма 5.08 мм на 4 контакта (KF128 / DG128 / Phoenix MKDS 1,5/4-5,08)"
        elif passive.match(val):
            note = "подобрать из JLCPCB Basic Parts по номиналу/типоразмеру"
        else:
            note = "уточнить номер LCSC под конкретную деталь"
        w.writerow([val, ",".join(sorted(refs)), fid, code, len(refs), note])

geom = os.path.join(out, "_geom.json")
if os.path.exists(geom):
    g = json.load(open(geom))
    netof = g.get("netof", {})
    with open(os.path.join(out, "PINOUT.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Header", "HeaderPin", "MCU_Pin", "Signal"])
        for k, mn in sorted(g["hdrmap"].items(), key=lambda kv: (kv[0].split(".")[0], int(kv[0].split(".")[1]))):
            ref, hn = k.split(".")
            w.writerow([ref, hn, mn, netof.get(str(mn), "")])
print("BOM.csv / PINOUT.csv ->", out)
