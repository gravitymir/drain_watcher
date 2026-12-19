#!/usr/bin/env python3
"""Генератор проекта KiCad: drain_watcher v4 - логгер тока утечки автомобильного аккумулятора
и узел внутренней шины CAN FD (fcan_internal).

Плата 50 мм шириной ложится прямо на шунт: два металлизированных отверстия H1/H2 -
на его измерительные винты (контакт Kelvin и крепёж), третье H3 посередине - на
центральный винт в пластик. Без шунта плата - самостоятельный модуль: ESP32-S3
(Wi-Fi, микрофон, колодки UART/I2C) плюс STM32G0B1 на шине.

    sh gen/check.sh          # сборка, разводка, проверки (kroute, без KiCad)

Состав:
- ядро узла шины из fcan_internal/lib/gen/core.py, без единой правки (стандарт:
  fcan_internal/docs/CORE.md): STM32G0B1, кварц, TCAN332G, две колодки шины J1/J2,
  AP2210 на 3.3 В, диоды SS34, USB-C для DFU, кнопки, светодиод, отладка J5;
- ESP32-S3-WROOM-1-N16R8 со своим USB-C, кнопками и своим стабилизатором 3.3 В на 1 А
  (цепь +3V3E): ядро даёт 300 мА, а ESP32 на передаче Wi-Fi берёт до 500 мА;
- INA228 (U8) на шунте, два I2S-микрофона ICS-43434 и усилитель динамика MAX98357A на
  одной шине I2S, пищалка, RGB-светодиод;
- питание только 5 В: шина или любой из двух USB-C (повербанк). Источники сходятся
  на общую +5V через диоды и друг в друга не текут. От аккумулятора плата не питается:
  провод BAT+ - только для замера напряжения; минус аккумулятора (опора INA228) - с винта
  шунта H2 через перемычку NT1.
- ESP32 <-> G0B1 - UART по плате: IO17/IO18 <-> USART2 PA3/PA2 (его же слушает ПЗУ-загрузчик
  G0B1: ESP32 прошивает его, IO5 - NRST через Q2, IO6 - BOOT0).

Позиционные обозначения ядра (U1-U3, U5, Y1, C4-C15, R8-R15, D3-D6, J1-J3, J5, SW1,
SW2, JP1) заняты; детали drain_watcher - на свободных номерах (CORE.md).
"""
import os, sys, json, re, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
# ядро шины - из соседнего репозитория, как есть; общие модули (kigen) - свои
FCAN = os.environ.get("FCAN_DIR") or os.path.normpath(os.path.join(HERE, "..", "..", "..", "fcan_internal"))
sys.path.append(os.path.join(FCAN, "lib", "gen"))
import kicadenv
kicadenv.stable_uuids("drain_watcher/build")   # одинаковые uuid при каждой сборке
import pcbnew
import pcbhelp
from pcbhelp import Builder, mm, tomm
import kigen
import core
pcbhelp.EXTRA_FPDIRS.append(os.path.join(FCAN, "lib", "gen", "footprints"))

OUT = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, ".."))
NAME = "drain_watcher"
FCU, BCU = pcbnew.F_Cu, pcbnew.B_Cu
W, WP = 0.2, 0.4                           # сигнал / питание

# ------------------------------------------------------------------ контур
X0, X1 = 100.0, 150.0
Y0, Y1 = 100.0, 190.0
BW, BH = X1 - X0, Y1 - Y0
XC = (X0 + X1) / 2

# Отверстия на шунт: измерительные винты M4 (3.8...4 мм) в отверстиях 5 мм через
# 40.8 мм - плата встаёт на шунты с расстоянием между винтами 39.6...42.0 мм
# (у чертежа производителя 41.5 +-0.5, у купленного шунта 40). Средний винт - в пластик.
SNS_DX = 40.8
YC = (Y0 + Y1) / 2                          # середина высоты: ось модуля и средний винт
# Отверстия - столбиком справа от модуля, вплотную к его курьтъярду (шунт под платой
# вертикально). Вместе с модулем это "пилон": остальное расставляется вокруг.
HX = 130.9

# Модуль ESP32 повёрнут антенной к левому краю (антенна вровень с краем), по центру
# высоты: ряд выводов 1-14 смотрит вниз (питание, EN, USB), ряд 27-40 - вверх (к
# колодкам), ряд 15-26 - вправо. Левее x = 106 на +-24 мм от оси - зона антенны.
MX, MY = 112.75, YC

# Колодки сверху: JST PH 2.0 боковые (S*B-PH-K-S), корпусом к верхнему краю,
# торец на 0.25 мм внутри края, ряд выводов на 6.25 мм ниже. Ставятся на заводе.
JST_FRONT = 6.25                            # от выводов до торца корпуса
JST_CY = 2.45                               # курьтъярд за крайним выводом (по ширине)
GY = Y0 + JST_FRONT + 0.25
# снизу - корпусом к нижнему краю (поворот 0), вывод 1 слева
YBUS2 = Y1 - JST_FRONT - 0.25
# справа - колодки боком к правому краю (поворот 90): выводы по вертикали
RX_PIN = X1 - JST_FRONT - 0.25
# USB-C (HRO TYPE-C-31-M-12): центр в 4.19 мм от края, курьтъярд +-5.32 по ширине
USB_IN, USB_CY = 4.19, 5.32


def spread(refs, x0, x1):
    """Разъёмы ряда вдоль края - с равными зазорами между курьтъярдами и до краёв
    (как space-evenly в CSS): ref -> левая граница курьтъярда."""
    w = {r: 2 * USB_CY if r in ("J3", "J4") else 2.0 * 3 + 2 * JST_CY for r in refs}
    gap = (x1 - x0 - sum(w.values())) / (len(refs) + 1)
    out, x = {}, x0 + gap
    for r in refs:
        out[r] = round(x, 2)
        x += w[r] + gap
    return out


# Верхний край: USB-C ядра, UART1, I2C, шина J1. Нижний: USB-C ESP32, UART0, шина J2.
TOP = spread(("J3", "J9", "J10", "J1"), X0, X1)
# снизу - зеркально верху: J4 под J3, J8 под J10, J2 под J1
BOT = {"J4": TOP["J3"], "J8": TOP["J10"], "J2": TOP["J1"]}   # USB-C J4 - ровно под J3

# ------------------------------------------------------------------ детали
R0603 = ("Resistor_SMD", "R_0603_1608Metric")
C0603 = ("Capacitor_SMD", "C_0603_1608Metric")
C0805 = ("Capacitor_SMD", "C_0805_2012Metric")
SOD123 = ("Diode_SMD", "D_SOD-123")
SOD123F = ("Diode_SMD", "D_SOD-123F")
BTN = ("Button_Switch_SMD", "SW_SPST_SKQG_WithoutStem")  # как SW1/SW2 ядра; деталь та же - XKB TS-1187A
EXTRA = "drain_watcher_extra"

# Группы колодок ESP32: (разъём, название, [(вывод модуля или None, цепь, подпись), ...]).
# Датчики на UART/I2C - с питанием в той же четвёрке, как у типовых модулей.
# UART1 и I2C - через матрицу GPIO ESP32-S3: в прошивке назначаются на эти выводы.
GROUPS = [
    ("J8", "UART0", [(None, "GND", "GND"), (None, "+3V3E", "3V3"),
                     ("37", "TXD0", "TX"), ("36", "RXD0", "RX")]),           # штатный UART0
    ("J9", "UART1", [(None, "GND", "GND"), (None, "+3V3E", "3V3"),
                     ("35", "U1_TX", "TX"), ("34", "U1_RX", "RX")]),         # IO42, IO41
    ("J10", "I2C", [(None, "GND", "GND"), (None, "+3V3E", "3V3"),
                    ("33", "I2C1_SCL", "SCL"), ("32", "I2C1_SDA", "SDA")]),  # IO40, IO39
]
# Колодки GPIO (J11) и расширения G0B1 (J6) убраны 13.12.2026: наружу выведены UART0,
# UART1 и I2C, а места на плате нужнее. Свободные выводы ESP32 и G0B1 не подключены.
HDR = [(pn, n) for _, _, pins in GROUPS for pn, n, _ in pins]
GPOS = {r: x + JST_CY for r, x in list(TOP.items()) + list(BOT.items())}   # x левого вывода
GREFS = tuple(g[0] for g in GROUPS)

XJ4 = BOT["J4"] + USB_CY                    # USB-C ESP32
# Справа - динамик J12, напротив усилителя U9: с 14.12.2026 оба на поле между микрофоном MK2
# и D1 (раньше - над шиной J2, Y12 = 175.69)
Y12 = 160.69                                # вывод 1 (нижний)
# Батарея J13 - на нижнем крае, посередине между USB-C J4 и UART0 J8
_l13 = BOT["J4"] + 2 * USB_CY
X13 = round(_l13 + (BOT["J8"] - _l13 - (2.0 + 2 * JST_CY)) / 2 + JST_CY, 2)   # вывод 1 (левый), ряд 2 мм

# Связь ESP32 <-> G0B1: UART. Цепь названа по направлению.
ESP_NETS = {"1": "GND", "40": "GND", "41": "GND", "2": "+3V3E", "3": "EN",
            "13": "EUSB_DM", "14": "EUSB_DP",
            "21": "SDA",        # IO13
            "20": "SCL",        # IO12
            "23": "ALERT",      # IO21, подтяжка - внутренняя
            # RGB-светодиод D11 (как D5 ядра: общий анод на 3.3 В), катоды через резисторы -
            # на ШИМ LEDC: "0" = горит. При загрузке ESP32 выводы - входы: светодиод погашен
            "8": "ELED_R",      # IO15
            "9": "ELED_G",      # IO16
            "17": "ELED_B",     # IO9
            "24": "MIC_SD",     # IO47
            # одна шина I2S на микрофоны и усилитель (полный дуплекс, I2S0): общие такты,
            # запись и опорный сигнал подавителя эха - отсчёт в отсчёт
            "22": "I2S_WS",     # IO14
            "19": "I2S_BCLK",   # IO11
            "27": "BOOT",       # IO0
            "12": "BZ_G",       # IO8 - затвор ключа пищалки (ШИМ)
            # усилитель динамика - на той же шине I2S: свои только данные и SD_MODE
            "4": "AMP_SD",      # IO4 - SD_MODE: низкий = усилитель выключен
            "7": "AMP_DIN",     # IO7 - данные к усилителю (I2S DOUT)
            # Связь с G0B1 - по его USART2 (PA2/PA3): этот UART слушает и ПЗУ-загрузчик
            # G0B1 (AN2606), так что по тому же каналу ESP32 и прошивает STM32. Сброс и
            # BOOT0 G0B1 - тоже от ESP32. Выводы не стрэппинговые, при загрузке ESP32 молчат.
            "10": "E2G",        # IO17 - TX ESP32 -> R22 1k -> RX G0B1 (PA3, UART_RX)
            "11": "UART_TX",    # IO18 - RX ESP32 <- TX G0B1 (PA2)
            "5": "E_NRST",      # IO5 - "1" = сброс G0B1 (через Q2, открытым стоком)
            "6": "E_BOOT0"}     # IO6 - "1" = BOOT0 G0B1 (PA14) через R23 1k: в загрузчик
for _pn, _n in HDR:
    if _pn:
        ESP_NETS[_pn] = _n

# Выводы G0B1, которые берёт узел (свободные по CORE.md)
MCU = {}

# (символ, значение, футпринт, {вывод: цепь}, (x, y, угол))
PARTS = {
    "U4": ("RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N16R8", ("RF_Module", "ESP32-S3-WROOM-1"),
           ESP_NETS, (MX, MY, 90)),
    "U8": ("Sensor_Energy:INA228", "INA228AIDGSR", ("Package_SO", "MSOP-10_3x3mm_P0.5mm"),
           {"1": "GND", "2": "GND", "3": "ALERT", "4": "SDA", "5": "SCL", "6": "+3V3E",
            "7": "GND", "8": "VBUS_S", "9": "INN", "10": "INP"}, (146.35, 144.03, 0)),   # у правого края: паяется вручную, к выводам свободный подход
    # Шунт: H1 - SNS+ (сторона кузова), H2 - SNS- (сторона аккумулятора). Земля платы -
    # тоже с H2 (минус аккумулятора), через перемычку NT1 у самого отверстия: земля и
    # измерительная SNS- сходятся только там, дальше SNS- идёт к R2 своей дорожкой.
    "H1": ("Mechanical:MountingHole_Pad", "SNS+", (EXTRA, "Shunt_Sense_D5.0mm"), {"1": "SNS_P"},
           (HX, YC - SNS_DX / 2, 0)),
    "H2": ("Mechanical:MountingHole_Pad", "SNS-", (EXTRA, "Shunt_Sense_D5.0mm"), {"1": "SNS_N"},
           (HX, YC + SNS_DX / 2, 0)),
    "NT1": ("Device:NetTie_2", "NetTie", ("NetTie", "NetTie-2_SMD_Pad0.5mm"), {"1": "GND", "2": "SNS_N"},
            (HX - 4.6, YC + SNS_DX / 2, 0)),
    "H3": ("Mechanical:MountingHole", "M4", (EXTRA, "Hole_NPTH_D5.0mm"), {}, (HX, YC, 0)),
    # Провод аккумулятора - один, BAT+ (плюс через предохранитель в проводе; только замер
    # напряжения, через R20; питание от аккумулятора убрано). Колодка JST PH на нижнем
    # крае, на 2 контакта (на 1 их не делают): оба - BAT+, провод в любое гнездо. Минус
    # аккумулятора плата берёт с винта шунта H2. С динамиком не перепутать: у J12 шаг 1.25 мм
    # (MX1.25), кабель PH 2.0 в него не входит.
    "J13": ("Connector_Generic:Conn_01x02", "BAT+",
            ("Connector_JST", "JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal"),
            {"1": "VBAT", "2": "VBAT"}, (X13, YBUS2, 0)),
    "J4": ("Connector:USB_C_Receptacle_USB2.0_16P", "USB-C", ("Connector_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12"),
           {"A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND",
            "A4": "EVBUS", "A9": "EVBUS", "B4": "EVBUS", "B9": "EVBUS",
            "A5": "ECC1", "B5": "ECC2", "A6": "EUSB_DP", "B6": "EUSB_DP",
            "A7": "EUSB_DM", "B7": "EUSB_DM", "SH": "GND"}, (XJ4, Y1 - USB_IN, 0)),

    # --- вход измерения (как на модуле INA228)
    "D1": ("Device:D_TVS", "SMF24CA", (EXTRA, "D_SOD-123F_Bidirectional"), {"1": "SNS_P", "2": "SNS_N"},
           (141.45, 151.47, 0)),
    "R1": ("Device:R", "10R", R0603, {"1": "INP", "2": "SNS_P"}, (134.635, 140.1, 180)),
    "R2": ("Device:R", "10R", R0603, {"1": "INN", "2": "SNS_N"}, (146.3, 147.6, 90)),
    "C3": ("Device:C", "100nF", C0603, {"1": "INP", "2": "INN"}, (148.22, 147.565, 90)),
    "R20": ("Device:R", "10k", ("Resistor_SMD", "R_1206_3216Metric"), {"1": "VBUS_S", "2": "VBAT"}, (137.43, 142.5125, 90)),
    "D2": ("Device:D_Zener", "SMF24A", SOD123F, {"1": "VBUS_S", "2": "GND"}, (145.7, 140.04, 180)),
    "C16": ("Device:C", "100nF", C0603, {"1": "VBUS_S", "2": "GND"}, (145.125, 136.71, 180)),
    "C17": ("Device:C", "100nF", C0603, {"1": "+3V3E", "2": "GND"}, (137.21, 137.775, 90)),
    "R6": ("Device:R", "4.7k", R0603, {"1": "SCL", "2": "+3V3E"}, (139.49, 147.425, 270)),
    "R5": ("Device:R", "4.7k", R0603, {"1": "SDA", "2": "+3V3E"}, (143.245, 147.7, 0)),
    # USB ESP32 - через свой диод "ИЛИ", 2 А: от этого USB питаются и ESP32 (до 0.5 А),
    # и усилитель на пиках (до 0.8 А) - B5819W на 1 А мало
    "D7": ("Device:D_Schottky", "SS24FL", SOD123F, {"1": "+5V", "2": "EVBUS"}, (127.5, 176.0, 90)),
    # запас +5V у входа USB ESP32: класс D берёт ток рывками (опыт voice_cell - просадка
    # до brownout ESP32). Несколько плоских 22 мкФ 0805 по плате вместо одной большой банки
    "C30": ("Device:C", "22uF", C0805, {"1": "+5V", "2": "GND"}, (124.5, 176.0, 90)),
    "R7": ("Device:R", "5.1k", R0603, {"1": "ECC1", "2": "GND"}, (104.385, 177.86, 180)),
    "R19": ("Device:R", "5.1k", R0603, {"1": "ECC2", "2": "GND"}, (109.085, 177.86, 0)),
    # +5V -> TLV75733 (3.3 В, 1 А) -> +3V3E: питание ESP32 и его окружения; левее
    # усилителя, над USB-C ESP32 (там, где был динамик)
    "U7": ("Regulator_Linear:TLV75733PDBV", "TLV75733PDBVR", ("Package_TO_SOT_SMD", "SOT-23-5"),
           {"1": "+5V", "2": "GND", "3": "+5V", "5": "+3V3E"}, (131.4, 155.2, 0)),
    "C20": ("Device:C", "22uF", C0805, {"1": "+5V", "2": "GND"}, (131.4, 158.6, 0)),
    "C21": ("Device:C", "10uF", C0805, {"1": "+3V3E", "2": "GND"}, (131.4, 151.8, 0)),
    # --- ESP32: развязка у вывода питания, RC на EN, кнопки
    "C18": ("Device:C", "100nF", C0603, {"1": "+3V3E", "2": "GND"}, (107.97, 156.84, 270)),
    "C25": ("Device:C", "1uF", C0603, {"1": "EN", "2": "GND"}, (113.4, 156.74, 90)),
    "R21": ("Device:R", "10k", R0603, {"1": "EN", "2": "+3V3E"}, (115.99, 156.895, 90)),
    "SW3": ("Switch:SW_Push", "RESET", BTN, {"1": "GND", "2": "EN"}, (110.59, 172.18, 0)),
    "SW4": ("Switch:SW_Push", "BOOT", BTN, {"1": "GND", "2": "BOOT"}, (109.97, 163.72, 90)),
    # --- RGB-светодиод ESP32 - такой же, как D5 ядра: XL-1615RGBC, общий анод на +3V3E,
    # катоды через резисторы (красный 1k, зелёный и синий 220R - как в ядре) на ШИМ ESP32
    "D11": ("Device:LED_RABG", "XL-1615RGBC", ("fcan_extra", "LED_RGB_Xinglight_XL-1615RGBC"),
            {"1": "ELED_RK", "2": "+3V3E", "3": "ELED_BK", "4": "ELED_GK"}, (124.065, 157.58, 270)),
    "R25": ("Device:R", "1k", ("Resistor_SMD", "R_0402_1005Metric"), {"1": "ELED_RK", "2": "ELED_R"},
            (118.29, 155.9, 180)),
    "R26": ("Device:R", "220R", ("Resistor_SMD", "R_0402_1005Metric"), {"1": "ELED_GK", "2": "ELED_G"},
            (121.46, 158.3, 180)),
    "R27": ("Device:R", "220R", ("Resistor_SMD", "R_0402_1005Metric"), {"1": "ELED_BK", "2": "ELED_B"},
            (121.91, 156.26, 90)),
    # --- два I2S-микрофона ICS-43434 на одной шине, разнесены по высоте платы (верх и
    # низ): ESP-SR с двумя микрофонами выделяет голос по направлению. 1 WS, 2 LR,
    # 3 GND, 4 SCK, 5 VDD, 6 SD. LR: MK1 = GND (левый канал), MK2 = VDD (правый).
    # Звуковой порт снизу, через отверстие в футпринте.
    "MK1": (core.SYMLIB + ":ICS-43434", "ICS-43434", ("Sensor_Audio", "InvenSense_ICS-43434-6_3.5x2.65mm"),
            {"1": "I2S_WS", "2": "GND", "3": "GND", "4": "I2S_BCLK", "5": "+3V3E", "6": "MIC_SD"},
            (139.5, 113.5, 0)),
    "C1": ("Device:C", "100nF", C0603, {"1": "+3V3E", "2": "GND"}, (142.57, 111.125, 90)),
    "MK2": (core.SYMLIB + ":ICS-43434", "ICS-43434", ("Sensor_Audio", "InvenSense_ICS-43434-6_3.5x2.65mm"),
            {"1": "I2S_WS", "2": "+3V3E", "3": "GND", "4": "I2S_BCLK", "5": "+3V3E", "6": "MIC_SD"},
            (139.5, 176.5, 0)),   # 13.5 мм от нижнего края - как MK1 от верхнего
    "C28": ("Device:C", "100nF", C0603, {"1": "+3V3E", "2": "GND"}, (143.4, 176.0, 90)),
    # SD (табл. 8 даташита): в паузах оба микрофона отпускают линию - 100k на землю
    "R17": ("Device:R", "100k", R0603, {"1": "MIC_SD", "2": "GND"}, (136.1, 175.4, 270)),
    # --- усилитель динамика MAX98357A (I2S, класс D, 3 Вт), как в voice_cell: 1 DIN,
    # 2 GAIN_SLOT (свободен = 9 дБ), 4 SD_MODE, 7/8 VDD, 9 OUTP, 10 OUTN, 14 LRCLK,
    # 16 BCLK, 3/11/15/EP - земля. Стоит рядом с колодкой динамика J12 (правый край),
    # выходами к ней: провода динамика короткие. Подавление эха -
    # программное (ESP-SR AEC): опорный сигнал - те же отсчёты, что уходят в усилитель.
    # BCLK и LRCLK - общие с микрофонами (одна шина I2S, полный дуплекс): приём и
    # передача идут по одним тактам. SD_MODE с IO4 в "1" (3.3 В) - усилитель играет
    # левый канал: в прошивке звук - в левый слот передачи.
    "U9": ("Audio:MAX98357A", "MAX98357A", ("Package_DFN_QFN", "TQFN-16-1EP_3x3mm_P0.5mm_EP1.6x1.6mm"),
           {"1": "AMP_DIN", "4": "AMP_SD", "7": "+5V", "8": "+5V",
            "9": "SPK+", "10": "SPK-", "14": "I2S_WS", "16": "I2S_BCLK",
            "3": "GND", "11": "GND", "15": "GND", "17": "GND"}, (138.0, 160.7, 0)),
    "C26": ("Device:C", "22uF", C0805, {"1": "GND", "2": "+5V"}, (139.0, 166.6, 0)),   # +5V справа
    "C29": ("Device:C", "22uF", C0805, {"1": "+5V", "2": "GND"}, (138.9, 164.4, 0)),
    # полимерный тантал 100 мкФ 10 В (KEMET T520, 70 мОм): в отличие от керамики почти не
    # теряет ёмкость под 5 В - основной запас для рывков тока усилителя; плоский, 2.1 мм
    "C31": ("Device:C_Polarized", "100uF", ("Capacitor_Tantalum_SMD", "CP_EIA-3528-21_Kemet-B"),
            {"1": "+5V", "2": "GND"}, (140.2, 155.6, 0)),
    "C27": ("Device:C", "100nF", C0603, {"1": "+5V", "2": "GND"}, (141.8, 164.8, 90)),
    # SD_MODE на земле, пока ESP32 загружается: без щелчка в динамике при включении
    "R18": ("Device:R", "100k", R0603, {"1": "AMP_SD", "2": "GND"}, (135.5, 156.9, 90)),
    # --- ESP32 прошивает G0B1 через его ПЗУ-загрузчик (USART2 + NRST + BOOT0), у выводов ESP32.
    # R22: TX ESP32 к RX G0B1 через 1k - USB-UART на консоли J5 его перебивает, не сгорая.
    "R22": ("Device:R", "1k", R0603, {"1": "E2G", "2": "UART_RX"}, (116.19, 161.85, 270)),
    # R23: BOOT0 через 1k - R11 (10k) держит его на земле, пока ESP32 молчит; кнопка
    # STM BOOT при ESP32 в "0" не замыкает 3.3 В на землю
    "R23": ("Device:R", "1k", R0603, {"1": "E_BOOT0", "2": "SWCLK"}, (120.64, 162.26, 90)),
    # Q2: сброс открытым стоком - ESP32 в "1" прижимает NRST; R24 держит затвор на
    # земле, пока ESP32 загружается: G0B1 не сбрасывается от включения ESP32
    "Q2": ("Transistor_FET:AO3400A", "AO3400A", ("Package_TO_SOT_SMD", "SOT-23"),
           {"1": "E_NRST", "2": "GND", "3": "NRST"}, (123.802, 162.35, 0)),
    "R24": ("Device:R", "10k", R0603, {"1": "E_NRST", "2": "GND"}, (127.32, 158.035, 90)),
    # --- внешняя шина I2C (отдельно от INA228: у датчиков вроде Si7021 тот же адрес 0x40)
    "R3": ("Device:R", "4.7k", R0603, {"1": "I2C1_SCL", "2": "+3V3E"}, (136.5, 117.5, 90)),
    "R4": ("Device:R", "4.7k", R0603, {"1": "I2C1_SDA", "2": "+3V3E"}, (138.0, 117.5, 90)),
    # --- пищалка: электромагнитная, пассивная (ШИМ с IO8). Ключ - N-MOSFET, диод гасит
    # выброс катушки, 10k держат затвор на земле, пока ESP32 загружается.
    "BZ1": ("Device:Buzzer", "MLT-5020", (EXTRA, "Buzzer_MLT-5020"),
            {"1": "+3V3E", "2": "BZ_N"}, (119.89, 175.16, 180)),
    "Q1": ("Transistor_FET:AO3400A", "AO3400A", ("Package_TO_SOT_SMD", "SOT-23"),
           {"1": "BZ_G", "2": "GND", "3": "BZ_N"}, (117.0, 168.5, 90)),
    "D10": ("Device:D", "1N4148WS", ("Diode_SMD", "D_SOD-323"), {"1": "+3V3E", "2": "BZ_N"}, (120.99, 166.22, 90)),
    "R16": ("Device:R", "10k", R0603, {"1": "BZ_G", "2": "GND"}, (124.0, 168.5, 90)),
}
# Колодки ESP32 сверху: поворот 180 - корпус к краю, вывод 1 справа; i-й слева - вывод n - i.
for _ref, _name, _pins in GROUPS:
    _n = len(_pins)
    PARTS[_ref] = ("Connector_Generic:Conn_01x%02d" % _n, _name,
                   ("Connector_JST", "JST_PH_S%dB-PH-K_1x%02d_P2.00mm_Horizontal" % (_n, _n)),
                   {str(_n - i): n for i, (_, n, _) in enumerate(_pins)},
                   (GPOS[_ref], YBUS2, 0) if _ref in BOT else (GPOS[_ref] + 2.0 * (_n - 1), GY, 180))
# Динамик: MX1.25 (PicoBlade) на 2 контакта, как у готовых динамиков с AliExpress.
# Динамик живёт в том же корпусе, наружу не выходит - колодка вертикальная (гнездо
# вверх, от платы): Molex 53398-0271 (SMD, C122410). Поворот 90 - выводы к усилителю
# слева (в 1.25 мм левее начала футпринта), вывод 1 ниже; курьтъярд в 0.5 мм от края.
J12_X = X1 - 0.5 - 3.5
PARTS["J12"] = ("Connector_Generic:Conn_01x02", "SPEAKER",
                ("Connector_Molex", "Molex_PicoBlade_53398-0271_1x02-1MP_P1.25mm_Vertical"),
                {"1": "SPK+", "2": "SPK-"}, (J12_X, Y12 - 1.0, 90))

# Ядро: где стоит каждая деталь. Состав - из core.py, не трогается.
CORE_AT = {
    # шина: J1 - четвёртой в верхнем ряду, J2 - у правого края
    "J1": (GPOS["J1"] + 6.0, GY, 180),
    "J2": (GPOS["J2"], YBUS2, 0),
    "U2": (133.0, 113.0, 0),
    "C6": (133.0, 110.4, 0),
    "C7": (132.49, 116.505, 90),
    "R8": (143.3, 113.78, 0),
    "JP1": (147.93, 112.395, 90),         # терминатор - у правого края: паять с краю
    "D3": (138.58, 126.73, 90),
    # микроконтроллер - справа внизу, у своего USB-C
    "U1": (119.0, 116.5, 180),
    "Y1": (127.0, 113.0, 90),
    "C4": (129.98, 110.72, 90),
    "C5": (123.62, 111.08, 90),
    "C8": (125.68, 117.26, 90),
    "C10": (126.98, 117.28, 90),
    "C9": (130.2, 117.9, 90),
    "C11": (128.34, 117.27, 90),
    "R11": (111.57, 119.31, 180),
    "C14": (121.0, 110.3, 0),
    "SW1": (146.08, 129.9, 270),
    "SW2": (146.15, 119.96, 90),
    "D5": (122.0, 130.5, 0),
    "R12": (124.8, 129.3, 90),
    "R13": (124.8, 131.7, 90),
    "R14": (119.3, 130.5, 90),
    # активность шины - жёлтый, у трансивера
    "D6": (140.23, 118.68, 270),
    "R15": (137.76, 121.88, 90),
    "J5": (109.0, 126.0, 90),          # отладка - на месте бывшей J6, у STM32
    # питание ядра: диод USB и LDO у USB-C
    "D4": (114.14, 131.09, 180),
    "U3": (131.5, 132.5, 0),
    "C12": (127.51, 133.265, 90),
    "C13": (134.5, 132.5, 90),
    "C15": (135.9, 132.5, 90),
    "J3": (TOP["J3"] + USB_CY, Y0 + USB_IN, 180),     # USB-C ядра - на верхнем крае
    "R9": (110.2, 113.5, 90),
    "R10": (105.49, 113.41, 0),
    "U5": (107.75, 116.562, 90),               # защита USB - на пути D+/D- от J3 к U1
}

b = Builder(layers=2)
core.place(b, CORE_AT)
for ref, (lid, val, (fl, fn), nets, (x, y, r)) in PARTS.items():
    b.place(ref, fl, fn, x, y, r, value=val)

# Отверстия на шунт - не детали: в BOM и в файл установки (CPL) не попадают.
NOPART = ("H1", "H2", "H3")
for _r in NOPART:
    _f = b.fps[_r]
    _f.Models().clear()
    _f.SetAttributes(_f.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
# Паяются вручную (DNP): завод их не ставит - в файл установки не попадают, в BOM - с пометкой.
# INA228 в продаже нет: микросхему переставляют с модуля Adafruit 5832 (тот же VSSOP-10).
HAND = ("U8",)
for _r in HAND:
    _f = b.fps[_r]
    _f.SetAttributes(_f.GetAttributes() | pcbnew.FP_DNP | pcbnew.FP_EXCLUDE_FROM_POS_FILES)

# JLCPCB для 2 слоёв сверлит от 0.3 мм: тепловые отверстия модуля - до 0.3.
for _p in b.fps["U4"].Pads():
    if _p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH and tomm(_p.GetDrillSize().x) < 0.3:
        _p.SetDrillSize(pcbnew.VECTOR2I(mm(0.3), mm(0.3)))
# MSOP-10: пады 0.35 при шаге 0.5 оставляют 0.15 мм; пад 0.3 вывод с запасом накрывает.
for _p in b.fps["U8"].Pads():
    _s = _p.GetSize()
    _p.SetSize(pcbnew.VECTOR2I(_s.x, mm(0.3)))
# SOT-23-8 (TCAN332): пады 0.5 при шаге 0.65 - тоже 0.15 мм; пад 0.45 даёт 0.2 и
# накрывает вывод (ширина до 0.38 по JEDEC MO-178).
for _p in b.fps["U2"].Pads():
    _s = _p.GetSize()
    _p.SetSize(pcbnew.VECTOR2I(_s.x, mm(0.45)))

# -------------------------------------------------------------------- схема
# SD микрофона - tri-state (табл. 8 даташита: в чужом полупериоде WS - высокий
# импеданс): два микрофона на одной линии SD - норма, а не конфликт выходов. У
# символа KiCad вывод - Output, поэтому свой символ в проектной библиотеке.
core.symbols(OUT, extra=[{"name": "ICS-43434", "from": "Sensor_Audio:ICS-43434",
                          "pins": {"6": ("SD", "tri_state")}}])
d = kigen.Design(NAME, "drain_watcher v4 - ESP32-S3 + INA228 + узел шины CAN FD, %.0fx%.0f mm, 2 layers"
                 % (BW, BH), paper="A1")
d.prepare()
core.add(d, mcu=MCU)
# Детали drain_watcher - под ядром (ядро занимает y до ~270 мм листа)
SCHAT = {"U4": (90, 360), "U8": (240, 330), "J4": (90, 470), "J13": (340, 330),
         "J8": (40, 310), "J9": (40, 340), "J10": (40, 370),
         "U7": (340, 450), "U9": (460, 340), "MK1": (460, 420), "MK2": (540, 420)}

small = [r for r in PARTS if r not in SCHAT]
for ref, (lid, val, (fl, fn), nets, _) in PARTS.items():
    at = SCHAT.get(ref)
    if at is None:
        i = small.index(ref)
        at = (180 + 25 * (i % 22), 500 + 25 * (i // 22))
    _pt = kigen.Part(ref, lid, val, "%s:%s" % (fl, fn), nets, at=at)
    if ref in NOPART:
        _pt.in_bom = False
    _pt.dnp = ref in HAND
    d.add(_pt)
# "Не в BOM" у символа - как у посадочного места на плате: паяная перемычка ядра JP1 в BOM
# не идёт (так помечен её футпринт), иначе сверка схемы с платой ругается на расхождение.
for _pt in d.parts:
    _f = b.fps.get(_pt.ref)
    if _f is not None and _f.GetAttributes() & pcbnew.FP_EXCLUDE_FROM_BOM:
        _pt.in_bom = False
# Источники, которые ERC не видит сам (GND и +5V флагами отмечает ядро)
for i, n in enumerate(["VBAT", "EVBUS"]):
    d.add(kigen.Part("#FLG%d" % (10 + i), "power:PWR_FLAG", "PWR_FLAG", "", {"1": n}, at=(400 + 25 * i, 300)))
core.check(d)

FPLIB = NAME
for _pt in d.parts:
    if ":" in _pt.footprint:
        _pt.footprint = FPLIB + ":" + _pt.footprint.split(":", 1)[1]
os.makedirs(OUT, exist_ok=True)
d.write_sch(os.path.join(OUT, NAME + ".kicad_sch"))
for p in d.parts:
    if p.ref.startswith("#"):
        continue
    for pn, net in p.nets.items():
        b.setnet(p.ref, pn, net)

# ESP32: проверка, что номера выводов модуля - те GPIO, что задуманы
_sym = {p.number: p.name for p in kigen.get_symbol("RF_Module:ESP32-S3-WROOM-1").pins}
for _pn, _want in (("21", "IO13"), ("20", "IO12"), ("23", "IO21"), ("8", "IO15"), ("9", "IO16"), ("17", "IO9"), ("5", "IO5"), ("6", "IO6"), ("27", "IO0"),
                   ("13", "USB_D-"), ("14", "USB_D+"), ("39", "IO1"), ("38", "IO2"), ("18", "IO10"), ("31", "IO38"), ("35", "IO42"),
                   ("24", "IO47"), ("22", "IO14"), ("19", "IO11"), ("12", "IO8"),
                   ("10", "IO17"), ("11", "IO18")):
    assert _sym[_pn] == _want or _want in _sym[_pn], (_pn, _sym[_pn], _want)
_gsym = {p.number: p.name for p in kigen.get_symbol("MCU_ST_STM32G0:STM32G0B1CBTx").pins}
assert "PA2" in _gsym["13"] and "PA3" in _gsym["14"], (_gsym["13"], _gsym["14"])   # USART2: связь и загрузчик

# ================================================================= разводка вручную
# Только то, что должно идти определённым путём. Остальное - route.py (kroute).
P = b.padxy
B = lambda net, pts, w=W: b.track(net, pts, BCU, w)


def pad_of(ref, net):
    """Пад детали с заданной цепью (для двухвыводных - тот, что нужен)."""
    for p_ in b.fps[ref].Pads():
        if p_.GetNetname() == net:
            q = p_.GetPosition()
            return (tomm(q.x), tomm(q.y))
    raise KeyError((ref, net))


# GND колодок верхнего ряда - общей шиной по нижнему слою сразу под выводами: иначе
# роутер отрезает земляные выводы от общей заливки
YGB = GY + 1.7
_gnds = sorted([pad_of(r, "GND") for r, _, _ in GROUPS if r in TOP] + [P("J1", "4")])
for _g in _gnds:
    B("GND", [_g, (_g[0], YGB)], WP)
B("GND", [(_gnds[0][0], YGB), (_gnds[-1][0], YGB)], WP)
# Земля мелких падов, к которым заливка не подходит: своей дорожкой на via
for _ref, _pn, _dx, _dy in (("U2", "2", -1.5, 0.0),     # TCAN332: средний вывод слева
                            ("R11", "2", 0.0, 1.0),     # подтяжка BOOT0 - под U1
                            ("R9", "2", 0.0, -1.0),     # CC1 у USB-C ядра
                            ("U5", "2", 0.0, 1.2),      # защита USB: земля - средний вывод
                            ("C25", "2", 1.0, 0.0),     # развязка у EN/питания ESP32
                            ("U8", "1", -0.9, 0.0),     # INA228: A1 = A0 = GND (адрес 0x40)
                            ("C1", "2", 0.0, -1.0),     # развязка MK1 у правого края
                            ("C6", "2", 1.0, 0.0),      # развязка TCAN332 под колодками
                            ("U3", "2", -1.5, 0.0),     # AP2210: средний вывод слева
                            ("U7", "2", -1.5, 0.0)):    # TLV75733: то же
    _g = P(_ref, _pn)
    b.track("GND", [_g, (_g[0] + _dx, _g[1] + _dy)], FCU, W)
    b.via("GND", _g[0] + _dx, _g[1] + _dy, dia=0.6, drill=0.3)
# Земля микрофонов: пад 3 у звукового отверстия маленький, заливка к нему не
# подходит - своей дорожкой вниз, за запретную зону под корпусом, на via
for _m in ("MK1", "MK2"):
    _g = P(_m, "3")
    _vy = tomm(b.fps[_m].GetPosition().y) + 2.5
    b.track("GND", [_g, (_g[0], _vy)], FCU, W)
    b.via("GND", _g[0], _vy, dia=0.6, drill=0.3)
b.track("GND", [P("U8", "1"), P("U8", "2")], FCU, W)    # A0 к A1, общее via выше
# GND вывода 7 (между VS и VBUS) - под корпусом к выводу 2: наружу ему некуда, отвод
# вправо запирает соседний VBUS (вывод 8)
_g7, _g2 = P("U8", "7"), P("U8", "2")
b.track("GND", [_g7, (_g7[0] - 0.75, _g7[1]), (_g2[0] + 0.75, _g2[1]), _g2], FCU, W)
# Усилитель повёрнут выходами (9, 10) вправо, к колодке динамика у правого края. Его
# VDD (выводы 7, 8 - нижний ряд) - вниз на C29: под QFN роутер к ним не протискивается
_c26 = pad_of("C29", "+5V")
_v7, _v8 = P("U9", "7"), P("U9", "8")
b.track("+5V", [_v7, _v8], FCU, W)
_xm, _yv = (_v7[0] + _v8[0]) / 2, _v7[1] + 0.9
b.track("+5V", [(_xm, _v7[1]), (_xm, _yv), (_c26[0], _yv), _c26], FCU, W)
# Земляные выводы усилителя (3, 11, 15) - внутрь, на центральную площадку (17, GND):
# иначе отдельный земляной отвод вывода 11 запирает соседний выход OUTN (10)
_ep = P("U9", "17")
for _pn in ("3", "11"):
    _q = P("U9", _pn)
    b.track("GND", [_q, (_ep[0], _q[1])], FCU, W)
_q = P("U9", "15")
b.track("GND", [_q, (_q[0], _ep[1])], FCU, W)
# Земля под STM32 (U1): нижняя заливка под корпусом окружена дорожками и без связи
# остаётся островом (~38 мм2, KiCad его выкидывает). Вывод 7 (GND) - коротко внутрь под
# корпус на via, оттуда по B.Cu к ещё трём via под корпусом: остров нижней заливки и
# кусочки верхней под корпусом привязаны к земле в нескольких точках.
_g7 = P("U1", "7")
_u1 = (tomm(b.fps["U1"].GetPosition().x), tomm(b.fps["U1"].GetPosition().y))
_sv = [(_g7[0] - 1.85, _g7[1]), (_u1[0], _u1[1]), (_u1[0] - 2.0, _u1[1] - 2.0), (_u1[0] - 2.0, _u1[1] + 2.0)]
b.track("GND", [_g7, _sv[0]], FCU, W)
for _v in _sv:
    b.via("GND", _v[0], _v[1], dia=0.6, drill=0.3)
b.track("GND", [_sv[0], _sv[1], _sv[2]], BCU, W)
b.track("GND", [_sv[1], _sv[3]], BCU, W)
# Земля у светодиода ядра D5 и C12, под краем ESP32 (между ними и отверстием H3): нижняя заливка там
# (~45 мм2) тоже оставалась островом. Две via к верхней земле по обе стороны ряда падов
# ESP32 (x 125.25), между собой - по B.Cu под падами.
_sv2 = [(127.0, 137.9), (123.7, 139.9)]
for _v in _sv2:
    b.via("GND", _v[0], _v[1], dia=0.6, drill=0.3)
b.track("GND", _sv2, BCU, W)
# Перемычка NT1 у H2: SNS- - коротко в кольцо H2, земля - на via (к обеим заливкам):
# к падам 0.5 мм роутер сам не подходит
_n1, _n2 = P("NT1", "1"), P("NT1", "2")
b.track("SNS_N", [_n2, (_n2[0] + 1.2, _n2[1])], FCU, W)
b.track("GND", [_n1, (_n1[0] - 0.9, _n1[1])], FCU, W)
b.via("GND", _n1[0] - 0.9, _n1[1], dia=0.6, drill=0.3)
# Динамик - вручную, две параллельные диагонали от выходов U9 к колодке J12 (0.5 мм):
# роутер ведёт широкую SPK+ вплотную к соседнему выводу и запирает SPK-. У падов - 0.2.
_o9, _o10 = P("U9", "9"), P("U9", "10")          # OUTP (ниже), OUTN
_k1, _k2 = P("J12", "1"), P("J12", "2")          # SPK+ (ниже), SPK-
def _spk(net, o, k, up):
    # 0.2 мм от пада вправо и на 0.6 мм в сторону своего вывода колодки, дальше 0.5 мм:
    # горизонталь и диагональ 45 градусов к выводу J12
    d = -0.6 if up else 0.6
    p1, p2 = (o[0] + 0.96, o[1]), (o[0] + 1.56, o[1] + d)
    b.track(net, [o, p1, p2], FCU, W)
    # к паду - последние 1.3 мм горизонтально: шаг колодки 1.25 мм, диагональ в упор
    # к своему паду задела бы соседний
    q = (k[0] - 1.3, k[1])
    b.track(net, [p2, (q[0] - abs(k[1] - p2[1]), p2[1]), q, k], FCU, 0.5)


_spk("SPK-", _o10, _k2, True)
_spk("SPK+", _o9, _k1, False)
# USB-C ESP32: два пада D- (A7, B7) - перемычкой под рядом падов, под корпусом
# разъёма (сверху от ряда её не провести: там между ними уходит D+ с A6)
_a7, _b7 = P("J4", "A7"), P("J4", "B7")
_yl = _a7[1] + 1.05
b.track("EUSB_DM", [_b7, (_b7[0], _yl), (_a7[0], _yl), _a7], FCU, 0.15)

for _t in b.b.GetTracks():
    _t.SetLocked(True)

# -------------------------------------------------- контур, полигоны, шелк
b.edge_rect(X0 + BW / 2, Y0 + BH / 2, BW, BH, 0.5)
# Заливка земли - от границы запретной зоны антенны (x = 106) вправо: левая полоса
# напротив модуля без меди на обоих слоях. Ниже модуля - на всю ширину.
XANT = MX - 6.75
YA0, YA1 = MY - 24.0, MY + 24.0            # полоса антенны по высоте (курьтъярд модуля)
for _ly in (FCU, BCU):
    z = pcbnew.ZONE(b.b)
    z.SetLayer(_ly)
    z.SetNet(b.net("GND"))
    z.SetLocalClearance(mm(0.25))
    z.SetMinThickness(mm(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(mm(0.3))
    z.SetThermalReliefSpokeWidth(mm(0.4))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    o = z.Outline()
    o.NewOutline()
    for px, py in ((X0 + 0.3, Y0 + 0.3), (X1 - 0.3, Y0 + 0.3), (X1 - 0.3, Y1 - 0.3), (X0 + 0.3, Y1 - 0.3),
                   (X0 + 0.3, YA1), (XANT, YA1), (XANT, YA0), (X0 + 0.3, YA0)):
        o.Append(mm(px), mm(py))
    b.b.Add(z)


def keepout(x0, y0, x1, y1, layers, vias=True, tracks=False):
    """Запретная зона (rule area) - её видит и DRC, и kroute."""
    z = pcbnew.ZONE(b.b)
    z.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    for ly in layers:
        ls.AddLayer(ly)
    z.SetLayerSet(ls)
    z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowTracks(tracks)
    z.SetDoNotAllowZoneFills(False)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    o = z.Outline()
    o.NewOutline()
    for px, py in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        o.Append(mm(px), mm(py))
    b.b.Add(z)


# Под микрофоном: без via на обоих слоях и без дорожек снизу - там звуковое отверстие.
for _m in ("MK1", "MK2"):
    _mk = b.fps[_m].GetPosition()
    _mx, _my = tomm(_mk.x), tomm(_mk.y)
    keepout(_mx - 1.45, _my - 1.85, _mx + 1.45, _my + 1.75, (FCU, BCU))
    keepout(_mx - 1.45, _my - 1.85, _mx + 1.45, _my + 1.75, (BCU,), vias=False, tracks=True)
# Вдоль нижнего края - без via
keepout(X0, Y1 - 1.2, X1, Y1, (FCU, BCU))
# Снизу H1/H2 к плате прижата медная лапка шунта (~9x8 мм): там на B.Cu только сам
# пад - ни дорожек, ни via, ни земляной заливки (маска - не изоляция под винтом).
for _h in ("H1", "H2"):
    _hp = b.fps[_h].GetPosition()
    _hx, _hy = tomm(_hp.x), tomm(_hp.y)
    keepout(_hx - 5.0, _hy - 5.0, _hx + 5.0, _hy + 5.0, (BCU,), vias=True, tracks=True)
    b.b.Zones()[-1].SetDoNotAllowZoneFills(True)
# Кварц Y1 с C4/C5 и дорожки OSC до выводов U1: снизу под ними - сплошная земля, без
# чужих дорожек и via (AN2867: наводки через паразитную ёмкость сбивают генератор).
# Свои цепи кварца идут сверху; заливка GND снизу разрешена. Границы - от торцов
# выводов U1 до C4 (правее - земляной via вывода 2 U2) и от земляных падов C4/C5 до
# низа кварца.
_yp = b.fps["Y1"].GetPosition()
_yx, _yy = tomm(_yp.x), tomm(_yp.y)
keepout(_yx - 3.1, _yy - 3.1, _yx + 3.0, _yy + 3.3, (BCU,), vias=True, tracks=True)

SZ, TH = 0.8, 0.15
BS = pcbnew.B_SilkS
FS = pcbnew.F_SilkS
# Колодки сверху: на лице - название под корпусом; на обороте - название у края,
# подписи выводов вертикально над выводами и черты между группами.
GT_FY = GY + 2.55
BUSPINS = [(None, n, l) for n, l in (("GND", "GND"), ("CANL", "CL"), ("CANH", "CH"), ("BUS5V", "5V"))]
_gx = []
for _ref, _name, _pins in [g for g in GROUPS if g[0] in TOP] + [("J1", "BUS", BUSPINS)]:
    _xs = [pad_of(_ref, n)[0] for _, n, _ in _pins]
    _gx.append((min(_xs), max(_xs)))
    _xc = (min(_xs) + max(_xs)) / 2
    b.text({"UART1": "ESP UART1", "I2C": "ESP I2C", "BUS": "STM CAN BUS"}.get(_name, _name),
           _xc + (0.07 if _name == "BUS" else 0.0), GT_FY - (0.05 if _name == "BUS" else 0.0),
           size=0.8, thick=0.15)
    b.text("STM CAN BUS" if _name == "BUS" else _name, _xc, Y0 + 1.0, layer=BS, size=1.0, thick=0.25, mirror=True)
    for _, n, lbl in _pins:
        x, y = pad_of(_ref, n)
        _t = b.text(lbl, x, y, layer=BS, size=0.8, thick=0.15, rot=90, mirror=True)
        _t.Move(pcbnew.VECTOR2I(0, mm(y - 1.1) - _t.GetBoundingBox().GetBottom()))
for (_, _r), (_l, _) in zip(_gx, _gx[1:]):
    _ln = pcbnew.PCB_SHAPE(b.b)
    _ln.SetShape(pcbnew.SHAPE_T_SEGMENT)
    _ln.SetStart(pcbnew.VECTOR2I(mm((_r + _l) / 2), mm(Y0 + 0.5)))
    _ln.SetEnd(pcbnew.VECTOR2I(mm((_r + _l) / 2), mm(GY - 1.1)))
    _ln.SetWidth(mm(0.15))
    _ln.SetLayer(BS)
    b.b.Add(_ln)
# Колодка шины снизу: название на лице над выводами, подписи выводов на обороте -
# вертикально над выводами. Динамик J12: "SPK" на лице, "+"/"-" на обороте.
for _ref, _name, _pins in ([g for g in GROUPS if g[0] in BOT] + [("J2", "BUS", BUSPINS)]
                           + [("J13", "BAT+", [("#1", "VBAT", "+"), ("#2", "VBAT", "+")])]):
    _pp = lambda k, n: P(_ref, k[1:]) if k and k.startswith("#") else pad_of(_ref, n)   # "#N" - пад по номеру
    _xs = [_pp(k, n)[0] for k, n, _ in _pins]
    b.text("STM CAN BUS" if _ref == "J2" else _name, (min(_xs) + max(_xs)) / 2, YBUS2 - 2.8, size=0.8, thick=0.15)
    b.text({"J13": "BAT+", "J2": "STM CAN BUS", "J8": "ESP UART0"}.get(_ref, _name), (min(_xs) + max(_xs)) / 2, Y1 - 1.6,
           layer=BS, size=1.0, thick=0.25, mirror=True)
    for k, n, lbl in _pins:
        x, y = _pp(k, n)
        _t = b.text(lbl, x, y, layer=BS, size=0.8, thick=0.15, rot=90, mirror=True)
        _t.Move(pcbnew.VECTOR2I(0, mm(y - 1.1) - _t.GetBoundingBox().GetBottom()))
# J13: значок аккумулятора на обороте над подписями - корпус и две клеммы, "+" над
# BAT+ (оба вывода колодки - BAT+, минус - с шунта); линии симметричны, зеркалить не нужно
_x = (P("J13", "1")[0] + P("J13", "2")[0]) / 2
_bx, _by = _x, YBUS2 - 7.0                   # центр корпуса значка


def _silk(pts, w=0.2):
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        _s = pcbnew.PCB_SHAPE(b.b)
        _s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        _s.SetStart(pcbnew.VECTOR2I(mm(x0), mm(y0)))
        _s.SetEnd(pcbnew.VECTOR2I(mm(x1), mm(y1)))
        _s.SetWidth(mm(w))
        _s.SetLayer(BS)
        b.b.Add(_s)


_silk([(_bx - 3.5, _by - 1.6), (_bx + 3.5, _by - 1.6), (_bx + 3.5, _by + 1.8),
       (_bx - 3.5, _by + 1.8), (_bx - 3.5, _by - 1.6)])                       # корпус
for _sx in (-2.2, 2.2):                                                       # клеммы
    _silk([(_bx + _sx - 0.7, _by - 1.6), (_bx + _sx - 0.7, _by - 2.4),
           (_bx + _sx + 0.7, _by - 2.4), (_bx + _sx + 0.7, _by - 1.6)])
_px = 2.2 if P("J13", "2")[0] > _x else -2.2                                  # сторона BAT+
_silk([(_bx + _px - 0.6, _by + 0.1), (_bx + _px + 0.6, _by + 0.1)])          # "+"
_silk([(_bx + _px, _by - 0.5), (_bx + _px, _by + 0.7)])
# Справа: название левее выводов подписи выводов на обороте - правее.
for _ref, _name, _lbls in (("J12", "SPK", (("1", "+"), ("2", "-"))),):
    _ys = [P(_ref, n)[1] for n, _ in _lbls]
    b.text(_name, RX_PIN + 3.76, Y12 - 6.6, size=0.8, thick=0.15)     # над крепёжным падом
    for n, _l in _lbls:
        x, y = P(_ref, n)
        # шаг 1.25 мм: подписи разведены от оси пары наружу ("+" ниже, "-" выше)
        y += 0.45 if n == "1" else -0.45
        _t = b.text(_l, x, y, layer=BS, size=0.8, thick=0.15, mirror=True)
        _t.Move(pcbnew.VECTOR2I(mm(x + 1.2) - _t.GetBoundingBox().GetLeft(), 0))
# J12: значок динамика на обороте левее выводов (с оборота - правее): магнит и
# раструб, раструб раскрывается от колодки
_ix, _iy = RX_PIN - 3.7, Y12 - 1.0
_silk([(_ix + 0.9, _iy - 0.7), (_ix + 2.1, _iy - 0.7), (_ix + 2.1, _iy + 0.7),
       (_ix + 0.9, _iy + 0.7), (_ix + 0.9, _iy - 0.7)])                     # магнит
_silk([(_ix + 0.9, _iy - 0.7), (_ix - 1.2, _iy - 1.8), (_ix - 1.2, _iy + 1.8),
       (_ix + 0.9, _iy + 0.7)])                                            # раструб
_sw = lambda r: (tomm(b.fps[r].GetPosition().x), tomm(b.fps[r].GetPosition().y))
b.text("ESP RST", _sw("SW3")[0], _sw("SW3")[1] + 3.7, size=1.0, thick=0.25)     # под кнопкой
b.text("ESP BOOT", _sw("SW4")[0] + 4.46, _sw("SW4")[1], size=1.0, thick=0.25, rot=270)
for _r, _l in (("SW1", "STM RST"), ("SW2", "STM BOOT")):          # левее кнопок у края
    b.text(_l, _sw(_r)[0] - 4.0, _sw(_r)[1], size=1.0, thick=0.25, rot=90)
b.text("RGB LED", _sw("D11")[0] - 2.695, _sw("D11")[1] + 2.38, size=0.8, thick=0.15)
# отладочная гребёнка J5 (горизонтально, вывод 1 слева): назначение выводов вертикально -
# на лице над рядом, на обороте под рядом
for _pn, _l in (("1", "3.3"), ("2", "SWDIO"), ("3", "SWCLK"), ("4", "GND"), ("5", "RST"), ("6", "TX"), ("7", "RX")):
    _q = P("J5", _pn)
    for _lay, _sg in ((FS, -1), (BS, 1)):
        _t = b.text(_l, _q[0], _q[1], layer=_lay, size=0.8, thick=0.15, rot=90, mirror=_lay == BS)
        _h = tomm(kicadenv.textbox(_t).GetWidth()) / 2
        _t.SetPosition(pcbnew.VECTOR2I(mm(_q[0]), mm(_q[1] + _sg * (1.35 + _h))))
# подписи отверстий - на обороте, рядом с ними (на лице место занято)
b.text("SNS+", HX - 0.43, YC - SNS_DX / 2 - 6.17, layer=BS, size=1.0, thick=0.2, mirror=True)
b.text("SNS-", HX - 0.2, YC + SNS_DX / 2 - 6.2, layer=BS, size=1.0, thick=0.2, mirror=True)
# какой USB-C чей: подпись рядом с разъёмом
b.text("USB STM", TOP["J3"] + USB_CY, Y0 + USB_IN + 6.4, size=0.8, thick=0.15)
b.text("USB ESP", XJ4, Y1 - 10.4, size=0.8, thick=0.15)


def _box(item):
    if item.GetClass() not in ("PCB_TEXT", "PCB_FIELD"):
        bb = item.GetBoundingBox()
        return (tomm(bb.GetLeft()), tomm(bb.GetTop()), tomm(bb.GetRight()), tomm(bb.GetBottom()))
    # textbox() - габарит без поворота: у надписи под 90 градусов меняем стороны
    bb = kicadenv.textbox(item)
    l, t, r, b_ = tomm(bb.GetLeft()), tomm(bb.GetTop()), tomm(bb.GetRight()), tomm(bb.GetBottom())
    if item.GetTextAngleDegrees() % 180 == 0:
        return (l, t, r, b_)
    cx, cy, hw, hh = (l + r) / 2, (t + b_) / 2, (r - l) / 2, (b_ - t) / 2
    return (cx - hh, cy - hw, cx + hh, cy + hw)


def _hit(a, c, m=0.15):
    return a[0] < c[2] + m and c[0] < a[2] + m and a[1] < c[3] + m and c[1] < a[3] + m


def _bot_obstacles():
    obs = []
    for _fp in b.b.GetFootprints():
        for _p in _fp.Pads():
            ls = _p.GetLayerSet()
            if ls.Contains(pcbnew.B_Cu) or _p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                bb = _p.GetBoundingBox()
                obs.append((tomm(bb.GetLeft()), tomm(bb.GetTop()), tomm(bb.GetRight()), tomm(bb.GetBottom())))
    for _d in b.b.GetDrawings():
        if _d.GetClass() in ("PCB_TEXT", "PCB_SHAPE") and _d.GetLayer() == BS:   # и значки
            bb = _d.GetBoundingBox()
            obs.append((tomm(bb.GetLeft()), tomm(bb.GetTop()), tomm(bb.GetRight()), tomm(bb.GetBottom())))
    return obs


def back_text(txt, anchor, size, rot=0, bold=False):
    """Надпись на обороте: ближайшее к anchor место, где она не ложится на пады и
    другие надписи."""
    obs = _bot_obstacles()
    t = b.text(txt, 0, 0, layer=BS, size=size, thick=size * 0.25, rot=rot, mirror=True)
    if bold:
        t.SetBold(True)
        t.SetTextThickness(mm(size * 0.25))
    cands = sorted(((X0 + 1.0 + 0.25 * i, Y0 + 1.0 + 0.25 * j)
                    for i in range(int((BW - 2) / 0.25)) for j in range(int((BH - 2) / 0.25))),
                   key=lambda p_: (p_[0] - anchor[0]) ** 2 + (p_[1] - anchor[1]) ** 2)
    for cx, cy in cands:
        t.SetPosition(pcbnew.VECTOR2I(mm(cx), mm(cy)))
        bb = t.GetBoundingBox()
        bx = (tomm(bb.GetLeft()), tomm(bb.GetTop()), tomm(bb.GetRight()), tomm(bb.GetBottom()))
        if bx[0] < X0 + 0.6 or bx[2] > X1 - 0.6 or bx[1] < Y0 + 0.6 or bx[3] > Y1 - 0.6:
            continue
        if any(_hit(bx, o, 0.2) for o in obs):
            continue
        return t
    print("  на обороте нет места для надписи", txt.split("\n")[0])
    return t


# Оборот: звуковые отверстия микрофонов - кольцо и подпись "MIC1 hole" / "MIC2 hole",
# чтобы их не приняли за лишние отверстия и не заклеили
for _i, _m in enumerate(("MK1", "MK2"), 1):
    for _p in b.fps[_m].Pads():
        if _p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            _c = pcbnew.PCB_SHAPE(b.b)
            _c.SetShape(pcbnew.SHAPE_T_CIRCLE)
            _c.SetCenter(_p.GetPosition())
            _c.SetEnd(_p.GetPosition() + pcbnew.VECTOR2I(mm(0.9), 0))
            _c.SetWidth(mm(0.2))
            _c.SetLayer(BS)
            b.b.Add(_c)
            _hx, _hy = tomm(_p.GetPosition().x), tomm(_p.GetPosition().y)
            _ht = b.text("MIC%d\nhole" % _i, _hx, _hy - 3.0, layer=BS, size=1.0, thick=0.25, mirror=True)
            _ht.SetBold(True)
            _ht.SetTextThickness(mm(0.25))
# Оборот: бренд и памятки
# памятки - на местах, выбранных пользователем (раньше их место искал back_text)
for _s, (_tx, _ty), _sz in (("Never crank\nthrough shunt!", (117.0, 167.3), 1.7),
                            ("BAT+ via 1 Amper fuse", (117.94, 172.4), 1.5)):
    _t = b.text(_s, _tx, _ty, layer=BS, size=_sz, thick=_sz * 0.25, mirror=True)
    _t.SetBold(True)
    _t.SetTextThickness(mm(_sz * 0.25))
# бренд, шунт и чьи разъёмы - на местах, выбранных пользователем: (текст, x, y, размер, угол, жирный)
for _s, _tx, _ty, _sz, _a, _bd in (("ASTechLab", 104.58, 131.81, 3.0, 90, False),
                                   ("DRAIN WATCHER v4", 104.88, 157.46, 1.1, 90, False),
                                   ("shunt 2.5 mOhm 30A 75mV", 102.5, 155.3, 1.0, 90, False),
                                   ("STM PINOUT", 118.1, 117.79, 1.2, 0, True),
                                   ("STM USB", 106.51, 110.63, 1.0, 0, False),
                                   ("ESP USB", 106.67, 179.47, 1.0, 0, False)):
    _t = b.text(_s, _tx, _ty, layer=BS, size=_sz, thick=_sz * 0.25, rot=_a, mirror=True)
    if _bd:
        _t.SetBold(True)
        _t.SetTextThickness(mm(_sz * 0.25))
back_text("SPEAKER", (RX_PIN - 3.7, Y12 + 2.6), 1.0, bold=True)


# Обозначения деталей: шрифт по нормам JLCPCB (0.8 / 0.15). Место ищется перебором
# вокруг детали: занятыми считаются пады, корпуса других деталей, надписи и край.
OBST = []
for _fp in b.b.GetFootprints():
    for _p in _fp.Pads():
        OBST.append(("pad", _box(_p)))
    if _fp.GetReference() == "U4":
        OBST.append(("crtyd", (MX - 12.75, MY - 9.0, MX + 12.75, MY + 9.0)))
        continue
    _cy = _fp.GetCourtyard(pcbnew.F_CrtYd)
    if _cy.OutlineCount():
        _bb = _cy.BBox()
        OBST.append(("crtyd", (tomm(_bb.GetLeft()), tomm(_bb.GetTop()),
                               tomm(_bb.GetRight()), tomm(_bb.GetBottom()))))
for _d in b.b.GetDrawings():
    if _d.GetClass() == "PCB_TEXT" and _d.GetLayer() == pcbnew.F_SilkS:
        OBST.append(("text", _box(_d)))


REF_AT = {"R25": (0.0, 1.17, 0), "R26": (0.0, 1.17, 0), "R27": (1.2, 0.0, 90), "R22": (1.26, 0.0, 90), "R23": (-1.49, 0.0, 90), "C20": (-2.4, -0.01, 90), "Q2": (0.357, 2.42, 180), "R24": (-1.46, -0.085, 90), "C27": (3.125, 0.0, 0), "MK1": (0.0, -2.945, 0), "U9": (-3.375, 2.475, 0), "C1": (2.09, -0.015, 90), "J5": (-2.6, 0.0, 90), "JP1": (-0.28, 2.475, 0), "D2": (0.0, -3.2, 0), "C16": (0.0, -1.45, 0), "C12": (-1.5, 0.285, 90), "C13": (-0.13, -2.18, 0), "C26": (0.35, 1.89, 0), "C28": (0.0, -1.375, 0), "C3": (-2.24, 0.03, 90),
          "C4": (0.01, 1.67, 0), "C7": (1.3, 0.065, 270), "D1": (3.47, -0.05, 0),
          "D11": (-0.045, -2.04, 180), "D3": (1.01, -4.24, 0), "R1": (-1.57, -0.085, 90),
          "R17": (1.54, -0.105, 270), "R18": (-1.53, 0.03, 90), "R3": (-1.6, 0.95, 90),
          "R4": (1.58, -1.17, 0), "U1": (-6.24, -0.93, 90), "U2": (2.89, 0.01, 90),
          "U4": (14.36, 8.25, 0), "Y1": (-0.01, -3.65, 0)}

REF_AT.update({"C10": (0.03, 2.1, 90), "C11": (0.0, -1.6, 0), "C12": (-1.41, -0.005, 90), "C17": (0.375, -1.33, 0), "C18": (1.59, 0.02, 90), "C21": (-2.43, -0.21, 90), "C25": (-1.45, -0.01, 90), "C27": (-0.195, 1.47, 0), "C4": (1.2, -0.47, 90), "C6": (1.77, 0.01, 0), "C8": (-0.39, 1.78, 90), "D1": (-3.13, 0.02, 0), "D4": (-4.51, -0.03, 90), "D7": (-1.97, 0.0, 90), "J3": (-5.16, 6.15, 0), "R10": (0.04, -1.22, 0), "R13": (1.2, 0.0, 90), "R19": (2.325, 0.11, 90), "R2": (0.17, 2.09, 180), "R22": (1.5, -0.02, 90), "R26": (-2.22, 0.03, 0), "R27": (-1.15, -0.06, 90), "R5": (-0.11, 2.19, 0), "R6": (-1.48, -0.055, 90), "R7": (0.025, -1.58, 0), "R9": (1.3, -0.05, 90), "U1": (-6.09, -0.67, 90), "U5": (-2.64, 0.068, 90)})   # подписи, переставленные пользователем
REF_AT.update({"D1": (-3.13, 0.02, 0), "R5": (0.055, 1.4, 0), "R20": (0.0, -3.225, 0), "R2": (0.0, 2.3, 0), "R1": (-0.085, 1.57, 0), "C17": (-1.33, -0.375, 90), "C16": (0.0, 1.45, 0), "C3": (0.03, 2.24, 0), "D2": (-3.2, 0.0, 90), "U8": (-4.6, 0.0, 90), "R6": (1.48, 0.055, 90)})   # INA228 с обвязкой поднят пользователем 13.12
REF_AT.update({"C11": (0.07, 2.07, 90), "C8": (0.02, 1.79, 90), "J3": (-4.73, 6.17, 0), "R13": (-0.57, 1.53, 180)})
REF_AT.update({"D7": (0.03, -2.87, 0), "C30": (0.0, 2.0, 0), "U9": (2.8, -1.91, 0), "C31": (0.39, 2.39, 0),
               "C26": (0.49, -1.72, 0), "R17": (0.46, -2.155, 0), "R18": (1.56, -0.005, 90)})   # D7 в SOD-123F шире - подпись над ним; C30 - под ним


def place_ref(fp):
    t = fp.Reference()
    t.SetTextSize(pcbnew.VECTOR2I(mm(SZ), mm(SZ)))
    t.SetTextThickness(mm(TH))
    ref = fp.GetReference()
    if ref in NOPART or ref in GREFS or ref in ("J1", "J2", "J12", "J13", "SW1", "SW2", "SW3", "SW4"):
        t.SetVisible(False)                 # у проводов, отверстий и колодок - свои подписи
        return
    t.SetVisible(True)
    if ref in REF_AT and REF_AT[ref] is None:   # места нет, а чужое место путает
        t.SetVisible(False)
        return
    if ref in REF_AT:
        dx, dy, a = REF_AT[ref]
        t.SetTextAngleDegrees(a)
        x0, y0 = tomm(fp.GetPosition().x) + dx, tomm(fp.GetPosition().y) + dy
        # место выбрано пользователем; если соседние надписи с тех пор сдвинулись и оно
        # наползает на текст или пад - ближайший свободный сдвиг (до 2 мм), а если и там
        # тесно - обычный поиск места вокруг детали
        best = None
        for k in range(21):
            r_ = 0.1 * k
            for i in range(1 if k == 0 else 16):
                ox, oy = r_ * math.cos(i * math.pi / 8), r_ * math.sin(i * math.pi / 8)
                t.SetPosition(pcbnew.VECTOR2I(mm(x0 + ox), mm(y0 + oy)))
                bx = _box(t)
                if bx[0] < X0 + 0.5 or bx[2] > X1 - 0.5 or bx[1] < Y0 + 0.5 or bx[3] > Y1 - 0.5:
                    continue
                if not any(_hit(bx, o, 0.08) for kind, o in OBST if kind != "crtyd"):
                    best = (ox, oy)
                    break
            if best:
                break
        if best is None:
            print("  обозначение", ref, "- у места пользователя тесно, ищется новое")
        else:
            if best != (0.0, 0.0):
                print("  обозначение %s сдвинуто на %.1f мм от места пользователя" % (ref, math.hypot(*best)))
            t.SetPosition(pcbnew.VECTOR2I(mm(x0 + best[0]), mm(y0 + best[1])))
            OBST.append(("text", _box(t)))
            return
    if ref == "U4":
        l, tp, r, bt = MX - 12.75, MY - 9.0, MX + 12.75, MY + 9.0
    else:
        cy = fp.GetCourtyard(pcbnew.F_CrtYd).BBox()
        l, tp, r, bt = tomm(cy.GetLeft()), tomm(cy.GetTop()), tomm(cy.GetRight()), tomm(cy.GetBottom())
    cx, cyy = (l + r) / 2, (tp + bt) / 2
    cands = [(cx + 4.0, cyy, 0)] if ref == "U4" else []
    for d_ in (0.0, 0.4, 0.8, 1.2, 1.8, 2.5):
        cands += [(cx, tp - 0.5 - d_, 0), (cx, bt + 0.5 + d_, 0), (l - 0.6 - d_, cyy, 90),
                  (r + 0.6 + d_, cyy, 90), (l - 1.6 - d_, cyy, 0), (r + 1.6 + d_, cyy, 0),
                  (l - 1.2 - d_, tp - 0.3, 0), (r + 1.2 + d_, tp - 0.3, 0),
                  (l - 1.2 - d_, bt + 0.3, 0), (r + 1.2 + d_, bt + 0.3, 0)]
    for strict in (True, False):
        for x, y, a in cands:
            t.SetTextAngleDegrees(a)
            t.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
            bx = _box(t)
            if bx[0] < X0 + 0.5 or bx[2] > X1 - 0.5 or bx[1] < Y0 + 0.5 or bx[3] > Y1 - 0.5:
                continue
            if bx[0] < XANT and bx[3] > YA0 and bx[1] < YA1:   # напротив антенны шелк не ставим
                continue
            if any(_hit(bx, o) for kind, o in OBST
                   if (strict or kind != "crtyd") and not (ref == "U4" and kind == "crtyd")):
                continue
            OBST.append(("text", bx))
            return
    print("  нет места для обозначения", ref, "- скрыто")
    t.SetVisible(False)


for _fp in sorted(b.b.GetFootprints(), key=lambda f: f.GetReference()):
    place_ref(_fp)

# Полярность на лице: "+" у плюсового вывода (анод диода и светодиода, плюс тантала и
# пищалки), "-" у минусового - если рядом есть место; "+" ставится всегда. Чтобы при
# осмотре и ручной пайке ориентация читалась без схемы. Пад: (плюс, минус или None).
POLAR = {"C31": ("1", "2"), "BZ1": ("1", "2"), "D2": ("2", "1"), "D3": ("2", "1"), "D4": ("2", "1"),
         "D6": ("2", "1"), "D7": ("2", "1"), "D10": ("2", "1"), "D5": ("2", None), "D11": ("2", None)}
PM_L, PM_W = 0.7, 0.15                       # длина черты значка, толщина


def _silk_boxes():
    """Габариты шелкографии лица: черты корпусов по отдельности (рамка - четыре стороны)."""
    out = []
    items = [g for f in b.b.GetFootprints() for g in f.GraphicalItems()] + list(b.b.GetDrawings())
    for g in items:
        if g.GetLayer() != pcbnew.F_SilkS or g.GetClass() in ("PCB_TEXT", "PCB_FIELD"):
            continue
        w = tomm(g.GetWidth()) / 2 if hasattr(g, "GetWidth") else 0.0
        if g.GetClass() in ("PCB_SHAPE", "FP_SHAPE") and g.GetShape() == pcbnew.SHAPE_T_RECT:
            x0_, y0_ = tomm(g.GetStart().x), tomm(g.GetStart().y)
            x1_, y1_ = tomm(g.GetEnd().x), tomm(g.GetEnd().y)
            for a_, c_ in (((x0_, y0_), (x1_, y0_)), ((x1_, y0_), (x1_, y1_)),
                           ((x1_, y1_), (x0_, y1_)), ((x0_, y1_), (x0_, y0_))):
                out.append((min(a_[0], c_[0]) - w, min(a_[1], c_[1]) - w, max(a_[0], c_[0]) + w, max(a_[1], c_[1]) + w))
        else:
            out.append(_box(g))
    return out


def polar_mark(ref, pad, sign, obst, ln=PM_L):
    """Значок sign ("+" / "-") у пада pad детали ref: ближайшее свободное место снаружи
    пада - по оси детали за падом, потом сбоку. Возвращает габарит или None."""
    fp = b.fps[ref]
    p = [q for q in fp.Pads() if q.GetNumber() == pad][0]
    px, py = tomm(p.GetPosition().x), tomm(p.GetPosition().y)
    cx, cy = tomm(fp.GetPosition().x), tomm(fp.GetPosition().y)
    pb = _box(p)
    hx, hy = (pb[2] - pb[0]) / 2, (pb[3] - pb[1]) / 2
    ux, uy = px - cx, py - cy
    if abs(ux) >= abs(uy):
        ax, ay, ha, hp = (1.0 if ux >= 0 else -1.0), 0.0, hx, hy
    else:
        ax, ay, ha, hp = 0.0, (1.0 if uy >= 0 else -1.0), hy, hx
    bx_, by_ = -ay, ax                       # поперёк оси
    r = ln / 2 + PM_W / 2
    cands = []
    for k in range(14):
        d = 0.15 * k
        cands.append((px + ax * (ha + 0.2 + r + d), py + ay * (ha + 0.2 + r + d)))
        for s_ in (1, -1):
            for t_ in (0.0, 0.5 * ha, ha + r):
                cands.append((px + bx_ * s_ * (hp + 0.2 + r + d) + ax * t_,
                              py + by_ * s_ * (hp + 0.2 + r + d) + ay * t_))
        # по диагонали наружу от центра детали (у мелких корпусов с четырьмя выводами)
        _sx, _sy = (1 if ux >= 0 else -1), (1 if uy >= 0 else -1)
        cands.append((px + _sx * (hx + 0.15 + r + d), py + _sy * (hy + 0.15 + r + d)))
    for mx, my in cands:
        box = (mx - r, my - r, mx + r, my + r)
        if box[0] < X0 + 0.5 or box[2] > X1 - 0.5 or box[1] < Y0 + 0.5 or box[3] > Y1 - 0.5:
            continue
        if any(_hit(box, o, m) for o, m in obst):
            continue
        # значок должен быть ближе к своему паду, чем к другим падам детали - иначе путает
        # и вообще ближе всех падов платы (не читался как чужой), и не дальше ~1 мм от пада
        _d = lambda q: math.hypot(tomm(q.GetPosition().x) - mx, tomm(q.GetPosition().y) - my)
        if _d(p) > max(hx, hy) + r + 1.0:
            continue
        if any(_d(q) <= _d(p) + 0.1 for f in b.b.GetFootprints() for q in f.Pads() if q is not p
               and not (f is fp and q.GetNumber() == pad)):
            continue
        segs = [((mx - ln / 2, my), (mx + ln / 2, my))]
        if sign == "+":
            segs.append(((mx, my - ln / 2), (mx, my + ln / 2)))
        for (x0_, y0_), (x1_, y1_) in segs:
            s = pcbnew.PCB_SHAPE(b.b)
            s.SetShape(pcbnew.SHAPE_T_SEGMENT)
            s.SetStart(pcbnew.VECTOR2I(mm(x0_), mm(y0_)))
            s.SetEnd(pcbnew.VECTOR2I(mm(x1_), mm(y1_)))
            s.SetWidth(mm(PM_W))
            s.SetLayer(pcbnew.F_SilkS)
            b.b.Add(s)
        return box
    return None


_pm_obst = [(o, 0.15) for kind, o in OBST if kind == "pad"] + \
           [(o, 0.1) for kind, o in OBST if kind == "text"] + [(o, 0.1) for o in _silk_boxes()]
for _fp in b.b.GetFootprints():                       # видимые обозначения после place_ref
    if _fp.Reference().IsVisible():
        _pm_obst.append((_box(_fp.Reference()), 0.1))
for _ref, (_pp, _mp) in sorted(POLAR.items()):
    for _pad, _sg in ((_pp, "+"), (_mp, "-")):
        if _pad is None:
            continue
        _bx = polar_mark(_ref, _pad, _sg, _pm_obst)
        if _bx is None:                               # тесно - значок поменьше (0.5 мм)
            _bx = polar_mark(_ref, _pad, _sg, _pm_obst, ln=0.5)
        if _bx is None:
            print("  %s: нет места для значка \"%s\"" % (_ref, _sg))
        else:
            _pm_obst.append((_bx, 0.1))

# пад 3 микрофона - только своей дорожкой: к нему у отверстия заливка подходит одной
# перемычкой, и DRC считает такое тепловое соединение неполным
for _m in ("MK1", "MK2"):
    for _p in b.fps[_m].Pads():
        if _p.GetNumber() == "3" and _p.GetSize().x < mm(0.4):
            b.pad_zone_connection(_p, pcbnew.ZONE_CONNECTION_NONE)
# земляные пады обоих USB-C - сплошным соединением
for _r in ("J3", "J4"):
    for _p in b.fps[_r].Pads():
        if _p.GetNetname() == "GND":
            b.pad_zone_connection(_p, pcbnew.ZONE_CONNECTION_FULL)

# (в самом конце: после Remove() SWIG в KiCad 10 теряет типы у прокси-объектов)
for _g in list(b.fps["U4"].GraphicalItems()):
    if _g.GetLayer() == pcbnew.F_SilkS and tomm(_g.GetBoundingBox().GetLeft()) < X0 + 0.2:
        b.fps["U4"].Remove(_g)

# ------------------------------------------------ своя библиотека футпринтов
LIBDIR = os.path.join(OUT, FPLIB + ".pretty")
os.makedirs(LIBDIR, exist_ok=True)
for _f in os.listdir(LIBDIR):
    if _f.endswith(".kicad_mod"):
        os.remove(os.path.join(LIBDIR, _f))
_saved = set()
for _fp in b.b.GetFootprints():
    _nm = str(_fp.GetFPID().GetLibItemName())
    if _nm not in _saved:
        try:
            _c = pcbnew.Cast_to_FOOTPRINT(_fp.Duplicate(False))
        except TypeError:
            _c = _fp.Duplicate()
        if _c.IsFlipped():
            _c.Flip(_c.GetPosition(), False)
        _c.SetPosition(pcbnew.VECTOR2I(0, 0))
        _c.SetOrientationDegrees(0)
        _c.SetReference("REF**")
        _c.SetValue(_nm)
        pcbhelp.footprint_save(LIBDIR, _c)
        _saved.add(_nm)
    _fp.SetFPID(pcbnew.LIB_ID(FPLIB, _nm))
print("библиотека проекта: %d футпринтов" % len(_saved))
with open(os.path.join(OUT, "fp-lib-table"), "w") as _t:
    _t.write('(fp_lib_table\n  (version 7)\n'
             '  (lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.pretty")(options "")(descr "Footprints used by this board"))\n)\n'
             % (FPLIB, FPLIB))

b.finish(os.path.join(OUT, NAME + ".kicad_pcb"), fill=False)

# Правила проекта - те, под которые плата разведена
_pro = os.path.join(OUT, NAME + ".kicad_pro")
_d = json.load(open(_pro)) if os.path.exists(_pro) else {"meta": {"filename": NAME + ".kicad_pro", "version": 3}}
_ns = _d.setdefault("net_settings", {})
_cls = _ns.setdefault("classes", [])
if not any(c.get("name") == "Default" for c in _cls):
    _cls.append({"name": "Default"})
for _c in _cls:
    if _c.get("name") == "Default":
        _c.update({"clearance": 0.2, "track_width": W, "via_diameter": 0.6, "via_drill": 0.3})
_ds = _d.setdefault("board", {}).setdefault("design_settings", {})
_ds.setdefault("rules", {}).update({"min_track_width": 0.127, "min_clearance": 0.2,
                                     "min_via_diameter": 0.45, "min_through_hole_diameter": 0.25,
                                     "min_copper_edge_clearance": 0.3,
                                     "min_via_annular_width": 0.1})
json.dump(_d, open(_pro, "w"), indent=2)
print("OK ->", OUT)
