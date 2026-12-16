#!/usr/bin/env python3
"""Автотрассировка платы kroute и скругление углов дугами, без KiCad.

    PYTHONPATH=<kroute>/python python gen/route.py drain_watcher.kicad_pcb [--reroute]

1. kroute route разводит всё, что не развела build.py (ручная разводка там
   заблокирована и остаётся как есть). Ширины цепей - CLASSES (правила [[net]]
   во временном kroute.toml), углы 45 градусов.
2. Новая медь кэшируется в drain_watcher.routes.json (kroute route --emit) с ключом
   .routes.key: пока не менялись детали, их места, цепи падов, ручная разводка и
   CLASSES, трассировщик не запускается, медь накладывает kroute apply. --reroute -
   развести заново.
3. Скругления новой меди (радиус до R_FILLET) и via в куски заливки, отрезанные
   новыми дорожками, ставит сам kroute (fillet, stitch в kroute.toml) - с проверкой
   зазоров, дуги и via тоже попадают в кэш. Здесь скругляется только ручная разводка
   build.py; дуги, из-за которых kroute drc нашёл нарушение зазора, откатываются.

kroute ищется как в pcbnew-заглушке: переменная KROUTE, иначе свежая сборка в
репозитории kroute.
"""
import hashlib, json, math, os, shutil, subprocess, sys, tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicadenv
kicadenv.stable_uuids("drain_watcher/route")   # дуги скруглений - с одинаковыми uuid
import pcbnew
from pcbnew.board import kroute_exe
from pcbhelp import mm, tomm, fill_zones

PCB = os.path.abspath(sys.argv[1])
REROUTE = "--reroute" in sys.argv
BASE = os.path.splitext(PCB)[0]
ROUTES, KEY = BASE + ".routes.json", BASE + ".routes.key"
R_FILLET = 1.0                              # мм, наибольший радиус скругления
TIMEOUT = 600                               # с, бюджет kroute route

# Ширина дорожек по цепям для kroute, мм. Остальное - из netclass (0.2).
CLASSES = {
    "pwr": (0.5, ["SPK+", "SPK-"]),
    "pwr4": (0.4, ["+5V", "EVBUS", "VBUS", "BUS5V", "+3V3E"]),
    # земле и 3.3 В ядра заходить на выводы LQFP с шагом 0.5 - уже
    "pwr3": (0.3, ["GND", "+3V3"]),
    "can": (0.25, ["CANH", "CANL"]),
    # пады USB-C - 0.3 мм с шагом 0.5: дорожка 0.2 между ними не проходит
    "usb": (0.15, ["USB_DP", "USB_DM", "CC1", "CC2", "EUSB_DP", "EUSB_DM", "ECC1", "ECC2"]),
}
# Дифпары: две дорожки рядом с постоянным зазором (CAN шины - как в fcan_internal)
PAIRS = [("CANH", "CANL", 0.25, 0.25), ("USB_DP", "USB_DM", 0.15, 0.15),
         ("EUSB_DP", "EUSB_DM", 0.15, 0.15)]


def kroute(*args):
    """kroute с разбором JSON-ответа; сбой - выход с его сообщением."""
    r = subprocess.run([kroute_exe(), *args], capture_output=True, text=True, encoding="utf-8")
    try:
        return json.loads(r.stdout)
    except ValueError:
        raise SystemExit("kroute %s: %s" % (args[0], (r.stderr or r.stdout).strip()[-1500:]))


def rules_toml():
    """CLASSES, PAIRS, скругления и сшивка -> kroute.toml."""
    out = ["fillet = %g\nstitch = true\n" % R_FILLET]
    for _, (w, nets) in sorted(CLASSES.items()):
        for n in nets:
            out.append('[[net]]\nmatch = "%s"\nwidth = %g\n' % (n, w))
    for p_, n_, w, g in PAIRS:
        out.append('[[pair]]\np = "%s"\nn = "%s"\nwidth = %g\ngap = %g\n' % (p_, n_, w, g))
    return "\n".join(out)


def P(v):
    return (tomm(v.x), tomm(v.y))


def fillet_all(board):
    """Каждый излом ручной (заблокированной) разводки из двух прямых отрезков (одна цепь,
    слой и ширина, без via и пада в точке излома) -> дуга, касательная к обоим. Новую
    медь скругляет kroute. Возвращает записи для отката."""
    tracks = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
    ends = {}
    for t in tracks:
        for e, pt in (("s", t.GetStart()), ("e", t.GetEnd())):
            k = (pt.x, pt.y, t.GetLayer(), t.GetNetCode())
            ends.setdefault(k, []).append((t, e))
    # точки, где к дорожке примыкает что-то ещё той же цепи (конец другой дорожки,
    # пад, via): дугу нельзя начинать дальше них, иначе примыкание повиснет в воздухе
    taps = {}
    for t in board.GetTracks():                 # и концы дуг, поставленных kroute
        if t.GetClass() == "PCB_VIA":
            continue
        for pt in (t.GetStart(), t.GetEnd()):
            taps.setdefault((t.GetLayer(), t.GetNetCode()), []).append(P(pt))
    for fp in board.GetFootprints():
        for p in fp.Pads():
            for ly in (pcbnew.F_Cu, pcbnew.B_Cu):
                if p.IsOnLayer(ly):
                    taps.setdefault((ly, p.GetNetCode()), []).append(P(p.GetPosition()))
    for t in board.GetTracks():
        if t.GetClass() == "PCB_VIA":
            for ly in (pcbnew.F_Cu, pcbnew.B_Cu):
                taps.setdefault((ly, t.GetNetCode()), []).append(P(t.GetPosition()))

    def room(c, u, l, key):
        """Сколько можно отрезать от отрезка c -> c + u*l до первого примыкания."""
        best = l
        for q in taps.get(key, ()):
            vx, vy = q[0] - c[0], q[1] - c[1]
            tpar = vx * u[0] + vy * u[1]
            if 1e-3 < tpar < l - 1e-3 and abs(vx * u[1] - vy * u[0]) < 0.01:
                best = min(best, tpar)
        return best

    blocked = []      # центры via и падов
    for t in board.GetTracks():
        if t.GetClass() == "PCB_VIA":
            blocked.append(P(t.GetPosition()))
    for fp in board.GetFootprints():
        for p in fp.Pads():
            blocked.append(P(p.GetPosition()))
    # сколько длины каждого отрезка можно забрать под дуги: по половине на каждый конец
    plans = []
    for (x, y, layer, net), lst in ends.items():
        if len(lst) != 2 or any(math.dist((tomm(x), tomm(y)), q) < 0.05 for q in blocked):
            continue
        (t1, e1), (t2, e2) = lst
        if t1.GetWidth() != t2.GetWidth() or not (t1.IsLocked() and t2.IsLocked()):
            continue
        c = (tomm(x), tomm(y))
        o1 = P(t1.GetEnd() if e1 == "s" else t1.GetStart())
        o2 = P(t2.GetEnd() if e2 == "s" else t2.GetStart())
        l1, l2 = math.dist(c, o1), math.dist(c, o2)
        if l1 < 1e-3 or l2 < 1e-3:
            continue
        u1 = ((o1[0] - c[0]) / l1, (o1[1] - c[1]) / l1)
        u2 = ((o2[0] - c[0]) / l2, (o2[1] - c[1]) / l2)
        cosa = max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1]))
        alpha = math.acos(cosa)                 # угол между отрезками в изломе
        if alpha > math.radians(179) or alpha < math.radians(20):
            continue
        tan_h = math.tan(alpha / 2)
        key = (layer, net)
        w = tomm(t1.GetWidth())
        dmax = min(0.5 * min(l1, l2), room(c, u1, l1, key) - w, room(c, u2, l2, key) - w) - 0.001
        d = min(R_FILLET / tan_h, dmax)
        r = d * tan_h
        if r < 0.15:
            continue
        p1 = (c[0] + u1[0] * d, c[1] + u1[1] * d)
        p2 = (c[0] + u2[0] * d, c[1] + u2[1] * d)
        bis = (u1[0] + u2[0], u1[1] + u2[1])
        bl = math.hypot(*bis)
        bis = (bis[0] / bl, bis[1] / bl)
        oc = r / math.sin(alpha / 2)
        mid = (c[0] + bis[0] * (oc - r), c[1] + bis[1] * (oc - r))
        plans.append((t1, e1, p1, t2, e2, p2, mid, c, layer, net))
    recs = []
    for t1, e1, p1, t2, e2, p2, mid, c, layer, net in plans:
        for t, e, p in ((t1, e1, p1), (t2, e2, p2)):
            v = pcbnew.VECTOR2I(mm(p[0]), mm(p[1]))
            t.SetStart(v) if e == "s" else t.SetEnd(v)
        a = pcbnew.PCB_ARC(board)
        a.SetStart(pcbnew.VECTOR2I(mm(p1[0]), mm(p1[1])))
        a.SetMid(pcbnew.VECTOR2I(mm(mid[0]), mm(mid[1])))
        a.SetEnd(pcbnew.VECTOR2I(mm(p2[0]), mm(p2[1])))
        a.SetWidth(t1.GetWidth())
        a.SetLayer(layer)
        a.SetNetCode(net)
        a.SetLocked(True)
        board.Add(a)
        recs.append({"arc": a.m_Uuid.AsString(), "c": c,
                     "t": [(t1.m_Uuid.AsString(), e1), (t2.m_Uuid.AsString(), e2)]})
    return recs


def drc():
    """kroute drc платы (заливку он перезаливает сам, в памяти)."""
    return kroute("drc", PCB)


# медь ближе зазора: по этим видам откатываются дуги
CLEARANCE = ("clearance", "tracks_crossing", "shorting_items", "copper_edge_clearance",
             "hole_clearance", "solder_mask_bridge")
# всё, что относится к трассировке (как ok в kroute drc)
ROUTING = CLEARANCE + ("hole_to_hole", "track_width", "via_diameter", "annular_width",
                       "drill_out_of_range", "track_dangling", "via_dangling", "items_not_allowed")


def drc_bad_items(kinds=CLEARANCE):
    """uuid дорожек и via, у которых DRC нашёл нарушение зазора или пересечение."""
    bad = set()
    for v in drc().get("markers", []):
        if v.get("type") in kinds:
            bad.update(u for u in v.get("uuids", []) if u)
    return bad


def revert(board, recs):
    """Откатить скругления: дуга убирается, отрезки снова сходятся в изломе."""
    byid = {t.m_Uuid.AsString(): t for t in board.GetTracks()}
    gone = []
    for r in recs:
        a = byid.get(r["arc"])
        if a is None:
            continue
        c = pcbnew.VECTOR2I(mm(r["c"][0]), mm(r["c"][1]))
        for u, e in r["t"]:
            t = byid[u]
            t.SetStart(c) if e == "s" else t.SetEnd(c)
        gone.append(a)
    for a in gone:
        board.Remove(a)


def drc_errors():
    """Нарушения трассировки (зазоры, ширины, висящая медь) плюс несоединённое."""
    kinds = {}
    for v in drc().get("markers", []):
        t = v.get("type")
        if t == "unconnected_items" or t in ROUTING:
            kinds[t] = kinds.get(t, 0) + 1
    if kinds:
        print("   DRC:", ", ".join("%s %d" % kv for kv in sorted(kinds.items())))
    return sum(kinds.values())


def board_key(b):
    """Ключ кэша разводки - по тому, что видит трассировщик: детали и их места, цепи
    падов, ручные дорожки и via, запретные зоны, ширины цепей."""
    rows = []
    for fp in b.GetFootprints():
        q = fp.GetPosition()
        pads = ",".join(sorted("%s=%s" % (p.GetNumber(), p.GetNetname()) for p in fp.Pads()))
        rows.append("fp %s %s %d %d %.1f %s" % (fp.GetReference(), fp.GetFPID().GetLibItemName(),
                                               q.x, q.y, fp.GetOrientationDegrees(), pads))
    for t in b.GetTracks():
        s_, e_ = t.GetStart(), t.GetEnd()
        rows.append("tr %s %s %d %d %d %d %d %d" % (t.GetClass(), t.GetNetname(), t.GetLayer(),
                                                   s_.x, s_.y, e_.x, e_.y, t.GetWidth()))
    for z in b.Zones():                     # запретные зоны трассировщик тоже видит
        if z.GetIsRuleArea():
            o = z.Outline()
            rows.append("ka %s %s" % (z.GetLayerSet().FmtHex(),
                                      [(o.CVertex(i).x, o.CVertex(i).y) for i in range(o.TotalVertices())]))
    rows.append(repr(sorted(CLASSES.items())) + repr(PAIRS))
    rows.append("kroute t=%d fillet=%g stitch" % (TIMEOUT, R_FILLET))
    return hashlib.sha256("\n".join(sorted(rows)).encode()).hexdigest()


def route(reroute):
    """kroute route (или кэш routes.json) -> медь на плате."""
    key = board_key(pcbnew.LoadBoard(PCB))
    cached = os.path.exists(ROUTES) and os.path.exists(KEY) and open(KEY).read().strip() == key
    tmp = tempfile.mkdtemp(prefix="route_")
    try:
        out = os.path.join(tmp, os.path.basename(PCB))
        if cached and not reroute:
            print("kroute: плата для трассировщика не изменилась - медь из", os.path.basename(ROUTES))
            r = kroute("apply", PCB, ROUTES, "-o", out)
            print("   дорожек %d, via %d" % (r.get("segments", 0), r.get("vias", 0)))
        else:
            cfg = os.path.join(tmp, "kroute.toml")
            open(cfg, "w", encoding="utf8").write(rules_toml())
            print("kroute route (до %d с)" % TIMEOUT)
            r = kroute("route", PCB, "-c", cfg, "-t", str(TIMEOUT), "-o", out, "--emit", ROUTES)
            st = r.get("stats", {})
            print("   %s: цепей %d, дорожек %d, via %d, %.1f с" % (r.get("status"), r.get("nets_routed", 0),
                  st.get("segments", 0), st.get("vias", 0), st.get("time_s", 0)))
            for u in r.get("unrouted", []):
                print("   не разведено %s: %s %s" % (u.get("net"), u.get("reason"), {k: v for k, v in u.items() if k not in ("net", "reason")}))
            for n in r.get("notes", []):
                print("  ", n)
            # острова заливки: что kroute пытался подключить и что откатил (снятые отводы - уже в notes)
            for ln in r.get("log", []) if isinstance(r.get("log"), list) else str(r.get("log", "")).splitlines():
                if any(s in ln for s in ("islands:", "island near")):
                    print("  ", ln.strip())
            if r.get("status") != "complete":
                raise SystemExit("kroute route: развести полностью не удалось")
            open(KEY, "w").write(key + "\n")
        shutil.copyfile(out, PCB)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def finish():
    """После трассировки: дуги на ручной разводке, откат тех, что нарушают зазор
    или попали в запретную зону."""
    b = pcbnew.LoadBoard(PCB)
    recs = fillet_all(b)
    print("скруглено изломов ручной разводки: %d" % len(recs))
    pcbnew.SaveBoard(PCB, b)
    for _ in range(4):
        bad = drc_bad_items(CLEARANCE + ("items_not_allowed",))
        back = [r for r in recs if r["arc"] in bad or any(u in bad for u, _ in r["t"])]
        if not back:
            break
        b = pcbnew.LoadBoard(PCB)
        revert(b, back)
        pcbnew.SaveBoard(PCB, b)
        recs = [r for r in recs if r not in back]
        print("  откат скруглений у нарушений зазора: %d" % len(back))
    fill_zones(PCB)


if any(t.GetClass() == "PCB_ARC" for t in pcbnew.LoadBoard(PCB).GetTracks()):
    raise SystemExit("плата уже разведена и скруглена - сначала заново build.py")
route(REROUTE)
finish()
n = drc_errors()
if n:
    raise SystemExit("после разводки DRC: нарушений %d" % n)
print("разводка: DRC чистый")
