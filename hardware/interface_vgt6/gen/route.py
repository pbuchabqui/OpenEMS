"""Roteia interface_vgt6.kicad_pcb com o Freerouting e costura o terra.

Uso (a partir de hardware/interface_vgt6/):
    FREEROUTING_JAR=/caminho/freerouting-1.9.0.jar python3 gen/route.py [--passes N]

Passos: exporta o DSN do KiCad; marca L2 (In1.Cu) como camada `power` (senão o roteador a usa para sinal e corta o
plano de terra); roda o Freerouting v1.9.0 sob xvfb-run (as versões 2.x precisam de Java 25 e a 2.1.0 entra em laço);
importa o SES; põe uma via de costura (0,6/0,3 mm) ao lado de cada pad SMD de PGND/SGND que ficou sem via, com a
trilha checada contra as outras redes. Sobrescreve o interface_vgt6.kicad_pcb.
"""
import math, os, re, shutil, subprocess, sys, tempfile

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)
PCB = os.path.join(OUT, "interface_vgt6.kicad_pcb")
JAR = os.environ.get("FREEROUTING_JAR", "freerouting-1.9.0.jar")
F = pcbnew.FromMM
M = pcbnew.ToMM
GND = ("SGND", "PGND")


def autoroute(work, src):
    dsn = os.path.join(work, "in.dsn")
    ses = os.path.join(work, "out.ses")
    shutil.copy(os.path.join(OUT, "interface_vgt6.kicad_pro"), os.path.join(work, "in.kicad_pro"))
    shutil.copy(src, os.path.join(work, "in.kicad_pcb"))
    b = pcbnew.LoadBoard(os.path.join(work, "in.kicad_pcb"))
    if not pcbnew.ExportSpecctraDSN(b, dsn):
        raise SystemExit("falha ao exportar DSN")
    s = open(dsn).read()
    s2 = s.replace("(layer In1.Cu\n      (type signal)", "(layer In1.Cu\n      (type power)", 1)
    if s2 == s:
        raise SystemExit("não achei a camada In1.Cu no DSN")
    open(dsn, "w").write(s2)
    log = os.path.join(work, "fr.log")
    with open(log, "w") as lf:
        subprocess.run(["xvfb-run", "-a", "java", "-jar", JAR, "-de", dsn, "-do", ses, "-mp", "10"], stdout=lf, stderr=lf, timeout=3000)
    if not os.path.exists(ses):
        raise SystemExit("o Freerouting não gerou o SES; veja " + log)
    b = pcbnew.LoadBoard(os.path.join(work, "in.kicad_pcb"))
    if not pcbnew.ImportSpecctraSES(b, ses):
        raise SystemExit("falha ao importar SES")
    return b


def drop_ground_fragments(b):
    """o Freerouting liga o terra "pelo plano" e deixa vias/trilhas soltas: remove, a costura refaz"""
    n = 0
    for t in list(b.GetTracks()):
        if t.GetNetname() in GND:
            b.Remove(t)
            n += 1
    print("restos de terra removidos:", n)


def stitch(b, VD=0.6, VH=0.3, CL=0.25, dists=(0.9, 1.1, 1.4, 1.8, 2.4, 3.0, 4.0)):
    tracks = list(b.GetTracks())
    segs = [t for t in tracks if t.GetClass() == "PCB_TRACK"]
    vias = [t for t in tracks if t.GetClass() == "PCB_VIA"]
    pads = [p for f in b.GetFootprints() for p in f.Pads()]
    box = b.GetBoardEdgesBoundingBox()
    X1, Y1 = M(box.GetRight()), M(box.GetBottom())

    def dseg(px, py, x1, y1, x2, y2):
        dx, dy = x2 - x1, y2 - y1
        L = dx * dx + dy * dy
        t = 0 if L == 0 else max(0, min(1, ((px - x1) * dx + (py - y1) * dy) / L))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    def padclear(x, y, net, r, layer=None):
        for p in pads:
            if p.GetNetname() == net or (layer is not None and not p.IsOnLayer(layer)):
                continue
            bb = p.GetBoundingBox()
            cx = min(max(x, M(bb.GetLeft())), M(bb.GetRight()))
            cy = min(max(y, M(bb.GetTop())), M(bb.GetBottom()))
            if math.hypot(x - cx, y - cy) < r:
                return False
        return True

    def ok(x, y, net):
        r = VD / 2 + CL
        if not (2 < x < X1 - 2 and 2 < y < Y1 - 2) or not padclear(x, y, net, r):
            return False
        for t in segs:
            if t.GetNetname() != net:
                a, e = t.GetStart(), t.GetEnd()
                if dseg(x, y, M(a.x), M(a.y), M(e.x), M(e.y)) < r + M(t.GetWidth()) / 2:
                    return False
        return all(v.GetNetname() == net or math.hypot(x - M(v.GetX()), y - M(v.GetY())) >= VD + CL for v in vias)

    def segok(p, x, y, net, L):
        px, py = M(p.GetX()), M(p.GetY())
        n = max(2, int(math.hypot(x - px, y - py) / 0.1))
        for i in range(1, n):
            sx, sy = px + (x - px) * i / n, py + (y - py) * i / n
            if not padclear(sx, sy, net, 0.125 + 0.25, L):
                return False
            for t in segs:
                if t.GetNetname() != net and t.GetLayer() == L:
                    a, e = t.GetStart(), t.GetEnd()
                    if dseg(sx, sy, M(a.x), M(a.y), M(e.x), M(e.y)) < 0.375 + M(t.GetWidth()) / 2:
                        return False
        return True

    def touched(p):
        bb = p.GetBoundingBox()
        L = p.GetLayer()
        if any(t.GetLayer() == L and (bb.Contains(t.GetStart()) or bb.Contains(t.GetEnd())) for t in segs):
            return True
        return any(bb.Contains(v.GetPosition()) for v in vias)

    added, fail = 0, []
    for p in pads:
        n = p.GetNetname()
        if n not in GND or p.GetAttribute() != pcbnew.PAD_ATTRIB_SMD or touched(p):
            continue
        px, py = M(p.GetX()), M(p.GetY())
        fpc = p.GetParentFootprint().GetPosition()
        base = math.atan2(py - M(fpc.y), px - M(fpc.x))
        done = False
        for dist in dists:
            for da in (0, 0.4, -0.4, 0.8, -0.8, 1.2, -1.2, 1.57, -1.57, 2.0, -2.0, 2.4, -2.4, 2.8, -2.8, 3.14):
                x, y = px + dist * math.cos(base + da), py + dist * math.sin(base + da)
                if ok(x, y, n) and segok(p, x, y, n, p.GetLayer()):
                    v = pcbnew.PCB_VIA(b)
                    v.SetPosition(pcbnew.VECTOR2I(F(x), F(y)))
                    v.SetWidth(F(VD))
                    v.SetDrill(F(VH))
                    v.SetNet(p.GetNet())
                    v.SetViaType(pcbnew.VIATYPE_THROUGH)
                    b.Add(v)
                    vias.append(v)
                    t = pcbnew.PCB_TRACK(b)
                    t.SetStart(p.GetPosition())
                    t.SetEnd(pcbnew.VECTOR2I(F(x), F(y)))
                    t.SetLayer(p.GetLayer())
                    t.SetWidth(F(0.25))
                    t.SetNet(p.GetNet())
                    b.Add(t)
                    segs.append(t)
                    added += 1
                    done = True
                    break
            if done:
                break
        if not done:
            fail.append("%s.%s(%s)" % (p.GetParentFootprint().GetReference(), p.GetNumber(), n))
    print("vias de costura (%.2f/%.2f):" % (VD, VH), added, "sem lugar:", fail)
    return fail


def one_pass(src, dst):
    work = tempfile.mkdtemp(prefix="route_")
    b = autoroute(work, src)
    drop_ground_fragments(b)
    pcbnew.SaveBoard(dst, b)


def main():
    if "--one" in sys.argv:      # um passe em processo próprio (o pcbnew não aguenta recarregar placas em sequência)
        i = sys.argv.index("--one")
        one_pass(sys.argv[i + 1], sys.argv[i + 2])
        return
    if "--finish" in sys.argv:   # só a costura, a partir de um passe já feito
        finish(sys.argv[sys.argv.index("--finish") + 1])
        return
    passes = 2
    if "--passes" in sys.argv:
        passes = int(sys.argv[sys.argv.index("--passes") + 1])
    src = PCB
    work = tempfile.mkdtemp(prefix="route_")
    for i in range(passes):
        dst = os.path.join(work, "pass%d.kicad_pcb" % (i + 1))
        subprocess.run([sys.executable, os.path.abspath(__file__), "--one", src, dst], check=True)
        src = dst
        print("passe", i + 1, "->", src, flush=True)
    finish(src)


def finish(src):
    b = pcbnew.LoadBoard(src)
    fail = stitch(b)
    if fail:
        # reserva: mínimo do .kicad_pro (via 0,5 mm, furo 0,3 mm) nos pads apertados
        stitch(b, VD=0.5, VH=0.3, CL=0.2)
    pcbnew.SaveBoard(PCB, b)
    print("roteado:", PCB)


if __name__ == "__main__":
    main()
