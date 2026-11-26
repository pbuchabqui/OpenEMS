"""Gera interface_vgt6.kicad_pcb: posicionamento por módulos funcionais sobre o particionamento de terra.

Uso (a partir de hardware/interface_vgt6/): python3 gen/pcbgen.py
Cria contorno, furos, planos de terra de L2 (SGND/PGND, como polígonos), footprints com nets e os módulos já
posicionados (sem trilhas). O roteamento é feito por gen/route.py. Rodar de novo apaga trilhas e edições.

Método: os conectores, os furos, a WeAct e os CIs/FETs/fusíveis (âncoras) vão em coordenadas fixas de módulo; cada
passivo é colocado junto ao pino com que se liga (desacoplamento no pino de alimentação do CI, resistores e diodos
no pino do sinal), sem sobreposição e dentro do domínio de terra (SGND ou PGND) da própria peça.
"""
import json, os, re, subprocess, sys, tempfile
import xml.etree.ElementTree as ET

import numpy as np
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)
SCH = os.path.join(OUT, "interface_vgt6.kicad_sch")
PCB = os.path.join(OUT, "interface_vgt6.kicad_pcb")
FPDIR = "/usr/share/kicad/footprints"
MM = pcbnew.FromMM
TOMM = pcbnew.ToMM

# ---- geometria (mm, origem no canto superior esquerdo, y para baixo) ------------------------------
BW, BH = 172.0, 118.0
XS, YS, XB = 120.0, 79.0, 50.0          # divisão de terra: SGND = [0,XS]x[0,YS] + [0,XB]x[YS,BH]; PGND = o resto
SGND_RECTS = [(0.0, 0.0, XS, YS), (0.0, YS, XB, BH)]
WEACT_W, WEACT_H = 38.62, 69.10
WX0, WY0 = 63.0, 6.0
HOLES = [(2.8, 2.8), (33.28, 2.8), (2.8, 66.3), (33.28, 66.3)]
P1_COL = {"odd": 4.064, "even": 1.524}
P2_COL = {"odd": 37.084, "even": 34.544}
ROW0 = 7.874
HEADERS = {"P1": P1_COL, "P2": P2_COL}
MARGIN = 0.25           # folga entre peças (courtyards/pads)
DOM_MARGIN = 0.7        # folga até a linha de divisão de terra

# conectores de borda: ref -> (borda, coordenada). top/bottom: x do canto esquerdo da caixa; left/right: y do topo da caixa
EDGE = {
    "J5": ("left", 3.0), "J6": ("left", 36.0),
    "J8": ("bottom", 34.5), "J2": ("bottom", 59.0), "J3": ("bottom", 88.0), "J7": ("bottom", 133.0),
    "J4": ("top", 103.3), "J1A": ("right", 44.0), "J1B": ("right", 70.0),
}
# âncoras: ref -> (x, y, rotação, módulo)  (centro da caixa)
ANCHORS = {
    # ETB (canto superior direito, junto de J4)
    "U8": (132, 21, 0, "ETB"), "F5": (147, 33, 0, "ETB"), "F6": (147, 41, 0, "Auxiliares"),
    # entrada de energia (PGND, lado direito): J1A/J1B na borda, fusíveis de entrada, PFETs e tronco para os ramais
    "F1": (147, 53, 0, "Entrada"), "F4": (147, 83, 0, "Entrada"),
    "Q1": (131, 53, 0, "Entrada"), "F2": (131, 63, 0, "Ramais"), "F3": (131, 71, 0, "Ramais"), "Q2": (131, 83, 0, "Entrada"),
    # buck 5 V e alimentação de sensores (PGND, canto superior)
    "U1": (140, 8, 0, "Buck 5 V"), "L1": (151, 8, 0, "Buck 5 V"), "U2": (55, 50, 0, "Sensor 5 V"),
    "P3": (56, 8, 0, "Terminais WeAct"), "P4": (56, 16, 0, "Terminais WeAct"),
    # injetores / ignição / auxiliares (faixa inferior, PGND)
    "Q3": (62, 97, 0, "Injetores"), "Q4": (74.5, 97, 0, "Injetores"), "Q5": (87, 97, 0, "Injetores"), "Q6": (99.5, 97, 0, "Injetores"),
    "Q7": (141, 98, 0, "Auxiliares"), "Q8": (147, 98, 0, "Auxiliares"), "Q9": (153, 98, 0, "Auxiliares"), "Q10": (159, 98, 0, "Auxiliares"),
    "C1": (63, 87, 0, "Injetores"), "C3": (107, 88, 0, "Ignição"), "C7": (126, 95, 0, "Auxiliares"),
    # buffers 5 V (SGND) na faixa ao lado do P2
    "U3": (113, 22, 90, "Injetores"), "U4": (113, 37, 90, "Ignição"), "U5": (113, 54, 90, "ETB"),
    "U6": (113, 64, 0, "ETB"), "U7": (113, 72, 0, "ETB"),
    # CKP / CMP e sensores (SGND, entre os conectores da borda esquerda e a WeAct)
    "U9": (24, 12, 0, "CKP VR"), "U10": (36, 14, 0, "CKP/CMP Hall"), "U11": (48, 14, 0, "CKP/CMP Hall"),
    "U12": (36, 26, 0, "CKP/CMP Hall"), "U13": (48, 26, 0, "CKP/CMP Hall"),
    # CAN e serviço (SGND, canto inferior esquerdo)
    "U14": (16, 106, 0, "CAN"), "D41": (40, 96, 0, "CAN"), "L2": (30, 96, 0, "CAN"),
    "J9": (5, 104, 0, "CAN"),
    "NT1": (116, 80, 0, "Terra"),
    "SW1": (90, 3, 90, "Injetores"),
}
# peças só de trilho: parceiro forçado (ref -> (ref do parceiro, pino))
PARTNER = {
    "C1": ("J2", "1"), "C2": ("J2", "1"), "C3": ("J3", "1"), "C4": ("J3", "1"),
    "C5": ("U8", "5"), "C6": ("U8", "5"), "C7": ("J7", "1"), "C8": ("J7", "1"),
    "D1": ("Q1", "3"), "D2": ("Q1", "1"), "D3": ("Q2", "3"), "D4": ("Q2", "1"), "R1": ("Q1", "1"), "R2": ("Q2", "1"), "C17": ("U2", "6"), "C16": ("U2", "6"), "C15": ("U2", "1"),
}

# rede de gate e grampo de cada injetor junto do FET; resistor de saída da ignição junto do conector
for _q, _r in (("Q3", (10, 11, 12, 7, 8, 9)), ("Q4", (14, 15, 16, 10, 11, 12)), ("Q5", (18, 19, 20, 13, 14, 15)), ("Q6", (22, 23, 24, 16, 17, 18))):
    for _i, _ref in enumerate(("R%d" % _r[0], "R%d" % _r[1], "R%d" % _r[2], "D%d" % _r[3], "D%d" % _r[4], "D%d" % _r[5])):
        PARTNER[_ref] = (_q, "2" if _ref == "D%d" % _r[4] else "1")
for _i, _r in enumerate(("R26", "R29", "R32", "R35")):
    PARTNER[_r] = ("J3", str(5 + _i))
POWER_NETS = re.compile(r"^(VBAT_.*|INJ\d_(G|GG|GD|TV|CON)|IGN\d_(G|CON)|ETB_(IN1|IN2|ILIM|M\+|M-)|PUMP_DRV|FAN_DRV|VVT_(INT|EXH)|.*_MCU_G)$")
DOMAIN_OVERRIDE = {"R95": "S"}      # divisor de VBATT: lado alto lido em alta impedância, fica com o MCU
GND_NETS = {"PGND", "SGND"}


def pt(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def load_fp(fpid):
    lib, name = fpid.split(":")
    fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)
    if fp is None:
        raise SystemExit("footprint não encontrado: " + fpid)
    return fp


def netlist():
    d = tempfile.mkdtemp()
    xml = os.path.join(d, "n.xml")
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml", "-o", xml, SCH], check=True, capture_output=True)
    root = ET.parse(xml).getroot()
    comps = {}
    for c in root.find("components"):
        sp = c.find("sheetpath")
        ls = c.find("libsource")
        comps[c.get("ref")] = dict(fp=c.findtext("footprint"), value=c.findtext("value"), part=(ls.get("part") if ls is not None else ""),
                                   sheet=(sp.get("names") if sp is not None else "/").strip("/"), pins={})
    for n in root.find("nets"):
        name = n.get("name")
        if name.startswith("unconnected"):
            continue
        for node in n.findall("node"):
            comps[node.get("ref")]["pins"][node.get("pin")] = name
    return comps


def bbox(fp):
    b = fp.GetBoundingBox(False)
    return TOMM(b.GetX()), TOMM(b.GetY()), TOMM(b.GetWidth()), TOMM(b.GetHeight())


def center(fp):
    x, y, w, h = bbox(fp)
    return x + w / 2, y + h / 2


def put_center(fp, cx, cy, rot=None):
    if rot is not None:
        fp.SetOrientationDegrees(rot)
    c = center(fp)
    p = fp.GetPosition()
    fp.SetPosition(pcbnew.VECTOR2I(p.x + MM(cx - c[0]), p.y + MM(cy - c[1])))


def pad_centroid(fp):
    ps = [p.GetPosition() for p in fp.Pads()]
    return TOMM(sum(p.x for p in ps) / len(ps)), TOMM(sum(p.y for p in ps) / len(ps))


def pad_xy(fp, number):
    for p in fp.Pads():
        if p.GetNumber() == number:
            return TOMM(p.GetX()), TOMM(p.GetY())
    return None


class Placer:
    def __init__(self, board, comps):
        self.board = board
        self.comps = comps
        self.fp = {}
        self.boxes = []          # (x0,y0,x1,y1) das peças já colocadas
        self.boxref = []
        self.module = {}
        self.placed = set()
        self.satload = {}

    # --- domínios ---
    def domain(self, ref):
        if ref in DOMAIN_OVERRIDE:
            return DOMAIN_OVERRIDE[ref]
        nets = set(self.comps[ref]["pins"].values())
        if any(POWER_NETS.match(n) for n in nets) or "PGND" in nets:
            return "P"
        if "SGND" in nets:
            return "S"
        return None

    @staticmethod
    def in_domain(dom, x0, y0, x1, y1):
        """x0..y1 são arrays; devolve máscara booleana"""
        if dom is None:
            return np.ones_like(x0, dtype=bool)
        inside = np.zeros_like(x0, dtype=bool)
        touch = np.zeros_like(x0, dtype=bool)
        for (a, b, c, d) in SGND_RECTS:
            inside |= (x0 >= a + DOM_MARGIN) & (x1 <= c - DOM_MARGIN) & (y0 >= b + DOM_MARGIN) & (y1 <= d - DOM_MARGIN)
            touch |= (x1 > a - DOM_MARGIN) & (x0 < c + DOM_MARGIN) & (y1 > b - DOM_MARGIN) & (y0 < d + DOM_MARGIN)
        return inside if dom == "S" else ~touch

    def register(self, ref, fp):
        x, y, w, h = bbox(fp)
        self.boxes.append((x - MARGIN, y - MARGIN, x + w + MARGIN, y + h + MARGIN))
        self.boxref.append(ref)
        self.placed.add(ref)

    def free_mask(self, x0, y0, x1, y1):
        ok = (x0 >= 0.6) & (y0 >= 0.6) & (x1 <= BW - 0.6) & (y1 <= BH - 0.6)
        if self.boxes:
            B = np.array(self.boxes)
            for i in range(0, len(x0), 4000):
                sl = slice(i, i + 4000)
                hit = ((x1[sl, None] > B[None, :, 0]) & (x0[sl, None] < B[None, :, 2]) &
                       (y1[sl, None] > B[None, :, 1]) & (y0[sl, None] < B[None, :, 3])).any(axis=1)
                ok[sl] &= ~hit
        return ok

    def place_near(self, ref, tx, ty, target_pad_net, partner_pad_xy, rots=(0, 90, 180, 270), radius=14.0, step=0.4, ignore_dom=False):
        """põe fp[ref] o mais perto possível de (tx,ty), com o pad da rede-alvo junto de partner_pad_xy"""
        fp = self.fp[ref]
        dom = None if ignore_dom else self.domain(ref)
        best = None
        gx = np.arange(-radius, radius + 1e-6, step)
        GX, GY = np.meshgrid(gx, gx)
        cxs = (tx + GX).ravel()
        cys = (ty + GY).ravel()
        for rot in rots:
            fp.SetOrientationDegrees(rot)
            c = center(fp)
            x, y, w, h = bbox(fp)
            ox, oy = x - c[0], y - c[1]
            pads = [(TOMM(p.GetX()) - c[0], TOMM(p.GetY()) - c[1], p.GetNetname()) for p in fp.Pads()]
            x0 = cxs + ox
            y0 = cys + oy
            x1, y1 = x0 + w, y0 + h
            ok = self.free_mask(x0, y0, x1, y1) & self.in_domain(dom, x0, y0, x1, y1)
            if not ok.any():
                continue
            tp = [(px, py) for px, py, n in pads if n == target_pad_net] or [(0.0, 0.0)]
            if partner_pad_xy is not None:
                d = np.min([np.hypot(cxs + px - partner_pad_xy[0], cys + py - partner_pad_xy[1]) for px, py in tp], axis=0)
                cost = d + 0.05 * np.hypot(cxs - tx, cys - ty)
            else:
                cost = np.hypot(cxs - tx, cys - ty)
            cost[~ok] = 1e9
            i = int(np.argmin(cost))
            if cost[i] < 1e8 and (best is None or cost[i] < best[0]):
                best = (cost[i], rot, cxs[i], cys[i])
        if best is None:
            return False
        put_center(fp, float(best[2]), float(best[3]), int(best[1]))
        self.register(ref, fp)
        return True


GENERIC_RAIL = 8      # redes com mais nós que isso não puxam peça (trilhos)


def main():
    comps = netlist()
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)
    nets = {}
    for c in comps.values():
        for n in c["pins"].values():
            if n not in nets:
                ni = pcbnew.NETINFO_ITEM(board, n)
                board.Add(ni)
                nets[n] = ni

    P = Placer(board, comps)
    for ref, c in sorted(comps.items()):
        fp = load_fp(c["fp"])
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.Reference().SetLayer(pcbnew.F_Fab)
        if ref in HEADERS:
            for p in fp.Pads():
                q = p.GetPosition()
                p.SetPosition(pcbnew.VECTOR2I(-q.x, q.y))
        for p in fp.Pads():
            n = c["pins"].get(p.GetNumber())
            if n:
                p.SetNet(nets[n])
        board.Add(fp)
        P.fp[ref] = fp

    # WeAct: soquetes P1/P2 e furos
    for ref, cols in HEADERS.items():
        P.fp[ref].SetPosition(pt(WX0 + cols["odd"], WY0 + ROW0))
        P.register(ref, P.fp[ref])
        P.module[ref] = "MCU (WeAct)"
    holes = sorted([r for r in P.fp if r.startswith("H")])
    for r, (hx, hy) in zip(holes, HOLES):
        P.fp[r].SetPosition(pt(WX0 + hx, WY0 + hy))
        P.register(r, P.fp[r])
    # a caixa da WeAct é zona proibida (placa por cima): bloqueia o miolo entre os soquetes
    P.boxes.append((WX0 + 6.5, WY0, WX0 + WEACT_W - 6.5, WY0 + WEACT_H))
    P.boxref.append("WeAct")

    # conectores de borda
    mod_of_conn = {"J1A": "Entrada", "J1B": "Entrada", "J2": "Injetores", "J3": "Ignição", "J4": "ETB", "J5": "CKP VR", "J6": "Sensores",
                   "J7": "Auxiliares", "J8": "CAN"}
    for ref, (edge, pos) in EDGE.items():
        fp = P.fp[ref]
        best = None
        for rot in ((0, 180) if edge in ("top", "bottom") else (90, 270)):
            fp.SetOrientationDegrees(rot)
            cx, cy = pad_centroid(fp)
            x, y, w, h = bbox(fp)
            ext = {"top": cy - y - (y + h - cy), "bottom": (y + h - cy) - (cy - y),
                   "right": (x + w - cx) - (cx - x), "left": (cx - x) - (x + w - cx)}[edge]
            if best is None or ext > best[0]:
                best = (ext, rot)
        fp.SetOrientationDegrees(best[1])
        x, y, w, h = bbox(fp)
        if edge == "top":
            tx, ty = pos, 1.0
        elif edge == "bottom":
            tx, ty = pos, BH - 1.0 - h
        elif edge == "left":
            tx, ty = 1.0, pos
        else:
            tx, ty = BW - 1.0 - w, pos
        p = fp.GetPosition()
        fp.SetPosition(pcbnew.VECTOR2I(p.x + MM(tx - x), p.y + MM(ty - y)))
        P.register(ref, fp)
        P.module[ref] = mod_of_conn[ref]

    # âncoras
    for ref, (x, y, rot, mod) in ANCHORS.items():
        if ref not in P.fp:
            continue
        put_center(P.fp[ref], x, y, rot)
        P.register(ref, P.fp[ref])
        P.module[ref] = mod

    # satélites: junto do pino a que se ligam
    node_count = {}
    by_net = {}
    for ref, c in comps.items():
        for pin, n in c["pins"].items():
            by_net.setdefault(n, []).append((ref, pin))
    for n, l in by_net.items():
        node_count[n] = len(l)
    pending = [r for r in comps if r not in P.placed]

    def signal_nets(ref):
        return [n for n in set(comps[ref]["pins"].values()) if n not in GND_NETS and node_count[n] <= GENERIC_RAIL]

    def rail_nets(ref):
        return [n for n in set(comps[ref]["pins"].values()) if n not in GND_NETS and node_count[n] > GENERIC_RAIL]

    def best_partner(ref):
        """(pontuação, parceiro, pino do parceiro, rede)"""
        if ref in PARTNER and PARTNER[ref][0] in P.placed:
            pr, pin = PARTNER[ref]
            return (9.0, pr, pin, comps[pr]["pins"][pin])
        cands = []
        for n in signal_nets(ref):
            for (r2, pin2) in by_net[n]:
                if r2 != ref and r2 in P.placed:
                    cands.append((1.0 / (node_count[n] - 1) + (0.2 if r2[0] in "UQJ" else 0), r2, pin2, n))
        if cands:
            return max(cands, key=lambda a: a[0])
        # só trilho + terra: pino de alimentação de um CI colocado
        for n in rail_nets(ref):
            ics = [(r2, pin2) for (r2, pin2) in by_net[n] if r2 in P.placed and r2[0] in "UQJF"]
            if ics:
                ics.sort(key=lambda a: P.satload.get((a[0], a[1]), 0))
                return (0.1, ics[0][0], ics[0][1], n)
        return None

    guard = 0
    while pending and guard < 2000:
        guard += 1
        scored = [(best_partner(r), r) for r in pending]
        scored = [(s, r) for s, r in scored if s is not None]
        if not scored:
            r = pending[0]
            print("AVISO: sem parceiro:", r, comps[r]["value"])
            P.place_near(r, 60, 60, None, None, radius=60, step=1.0)
            pending.remove(r)
            continue
        (sc, partner, ppin, net), ref = max(scored, key=lambda a: a[0][0])
        pad = pad_xy(P.fp[partner], ppin)
        ok = P.place_near(ref, pad[0], pad[1], net, pad, radius=14.0 if P.fp[ref].GetPadCount() < 4 else 22.0)
        if not ok:
            ok = P.place_near(ref, pad[0], pad[1], net, pad, radius=40.0, step=0.8)
        if not ok:
            print("AVISO: fora do domínio de terra:", ref, comps[ref]["value"], "(parceiro %s)" % partner)
            ok = P.place_near(ref, pad[0], pad[1], net, pad, radius=40.0, step=0.8, ignore_dom=True)
        if not ok:
            print("AVISO: não coube:", ref, comps[ref]["value"])
            P.place_near(ref, 85, 60, None, None, radius=80, step=1.0)
        P.satload[(partner, ppin)] = P.satload.get((partner, ppin), 0) + 1
        P.module[ref] = P.module.get(partner, "?")
        pending.remove(ref)

    # contorno
    outline = pcbnew.PCB_SHAPE(board)
    outline.SetShape(pcbnew.SHAPE_T_RECT)
    outline.SetStart(pt(0, 0))
    outline.SetEnd(pt(BW, BH))
    outline.SetLayer(pcbnew.Edge_Cuts)
    outline.SetWidth(MM(0.1))
    board.Add(outline)

    def zone(layer, net, pts):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(nets[net])
        z.SetIsFilled(False)
        ol = z.Outline()
        ol.NewOutline()
        for px, py in pts:
            ol.Append(MM(px), MM(py))
        z.SetMinThickness(MM(0.2))
        board.Add(z)

    zone(pcbnew.In1_Cu, "SGND", [(0, 0), (XS, 0), (XS, YS), (XB, YS), (XB, BH), (0, BH)])
    zone(pcbnew.In1_Cu, "PGND", [(XS, 0), (BW, 0), (BW, BH), (XB, BH), (XB, YS), (XS, YS)])

    # caixas de módulo (documentação, camada Cmts.User)
    groups = {}
    for ref, m in P.module.items():
        if ref.startswith("H") or ref in ("P1", "P2"):
            continue
        x, y, w, h = bbox(P.fp[ref])
        g = groups.setdefault(m, [1e9, 1e9, -1e9, -1e9])
        g[0], g[1], g[2], g[3] = min(g[0], x), min(g[1], y), max(g[2], x + w), max(g[3], y + h)
    for m, (x0, y0, x1, y1) in groups.items():
        r = pcbnew.PCB_SHAPE(board)
        r.SetShape(pcbnew.SHAPE_T_RECT)
        r.SetStart(pt(x0 - 0.8, y0 - 0.8))
        r.SetEnd(pt(x1 + 0.8, y1 + 0.8))
        r.SetLayer(pcbnew.Cmts_User)
        r.SetWidth(MM(0.15))
        board.Add(r)
        t = pcbnew.PCB_TEXT(board)
        t.SetText(m)
        t.SetPosition(pt(x0 + 1.0, y0 - 1.6))
        t.SetLayer(pcbnew.Cmts_User)
        t.SetTextSize(pcbnew.VECTOR2I(MM(1.2), MM(1.2)))
        board.Add(t)
    for (a, b, c, d) in [(XS, 0, XS, YS), (XB, YS, XS, YS), (XB, YS, XB, BH)]:
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(pt(a, b))
        s.SetEnd(pt(c, d))
        s.SetLayer(pcbnew.Cmts_User)
        s.SetWidth(MM(0.3))
        board.Add(s)

    board.Save(PCB)
    json.dump({r: m for r, m in P.module.items()}, open(os.path.join(HERE, "modules.json"), "w"), indent=1)

    pro = os.path.join(OUT, "interface_vgt6.kicad_pro")
    d = json.load(open(pro))
    d["net_settings"] = {
        "classes": [
            {"name": "Default", "clearance": 0.15, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3},
            {"name": "Potencia", "clearance": 0.3, "track_width": 3.5, "via_diameter": 1.0, "via_drill": 0.5},
            {"name": "Potencia_media", "clearance": 0.25, "track_width": 1.5, "via_diameter": 0.8, "via_drill": 0.4},
        ],
        "meta": {"version": 4},
        "netclass_patterns": [
            {"netclass": "Potencia", "pattern": "VBAT_*"},
            {"netclass": "Potencia_media", "pattern": "INJ*_CON"},
            {"netclass": "Potencia_media", "pattern": "ETB_M*"},
            {"netclass": "Potencia_media", "pattern": "+5V"},
            {"netclass": "Potencia_media", "pattern": "PGND"},
            {"netclass": "Potencia_media", "pattern": "PUMP_DRV"},
            {"netclass": "Potencia_media", "pattern": "FAN_DRV"},
            {"netclass": "Potencia_media", "pattern": "VVT_INT"},
            {"netclass": "Potencia_media", "pattern": "VVT_EXH"},
        ],
    }
    json.dump(d, open(pro, "w"), indent=2)
    print("footprints:", len(list(board.GetFootprints())), "nets:", len(nets))


if __name__ == "__main__":
    main()
