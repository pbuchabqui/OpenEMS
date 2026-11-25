#!/usr/bin/env python3
"""Captura e análise do MAP bruto por dente (página 0x0E, comando 'M').

Sem motor ainda: o analisador é validado com capturas sintéticas (`selftest`, no CI). Com motor,
`capture` arma a captura no firmware, espera 8 ciclos de 720° e grava a página em um arquivo; `analyze`
mede a ondulação de admissão e decide se vale ligar a janela angular de MAP.

Uso (placa em /dev/ttyACM0; só lê o ADC, não mexe em saída nem em calibração):

    python3 -I tools/map_capture.py capture --port /dev/ttyACM0 --out cap.bin   # arma, espera, lê, analisa
    python3 -I tools/map_capture.py analyze cap.bin
    python3 -I tools/map_capture.py selftest

Formato da página: src/drv/map_capture.h. Cada amostra é a última conversão do ADC disponível quando
o dente chega (conversão disparada no máximo um dente antes; confirmar o alinhamento na bancada).
O analisador usa o ângulo de motor = ângulo do gatilho + trigger_tooth0_engine_deg (cabeçalho), a mesma
referência do escalonador, e a ordem de disparo 0-2-3-1 de engine_config.h.

Critério para ligar a janela (escrito antes dos dados, para não ser ajustado a eles): ligar
map_window_use_for_fuel só se a ondulação que sobra na saída do IIR do driver passar de
RIPPLE_LIMIT_PCT do MAP médio, em regime, em mais da metade dos pontos da grade rpm × carga; depois
recalibrar o AE e o X-τ. O limite abaixo é um ponto de partida, não uma medida.
"""
import argparse
import math
import struct
import sys
import time

KPA_PER_COUNT = 300.0 / 4095.0       # sensor de 3 bar absoluto, ADC de 12 bits (sensors.cpp)
HEADER_BYTES = 24
SAMPLE_BYTES = 3
SAMPLES_PER_CYCLE = 116
STATES = {0: "IDLE", 1: "ARMED", 2: "CAPTURING", 3: "DONE", 4: "ABORTED"}
FIRING_ORDER = (0, 2, 3, 1)           # engine_config.h kFiringOrder: posição → cilindro
RIPPLE_LIMIT_PCT = 3.0                # ondulação pico a pico residual após o IIR, % do MAP médio


# ── Página 0x0E ─────────────────────────────────────────────────────────────────────────

def parse_page(page: bytes) -> dict:
    if len(page) < HEADER_BYTES or page[0] != 1:
        raise ValueError("página 0x0E ausente ou de versão desconhecida")
    count = struct.unpack_from("<H", page, 2)[0]
    cap = {
        "state": page[1], "count": count,
        "requested": struct.unpack_from("<H", page, 4)[0], "cycles": page[6],
        "rpm_first_x10": struct.unpack_from("<I", page, 8)[0],
        "rpm_last_x10": struct.unpack_from("<I", page, 12)[0],
        "trigger_deg": struct.unpack_from("<H", page, 16)[0],
        "per_cycle": struct.unpack_from("<H", page, 18)[0],
        "raw": [], "valid": [], "tooth": [], "phase_a": [],
    }
    if len(page) < HEADER_BYTES + count * SAMPLE_BYTES:
        raise ValueError("página truncada")
    for i in range(count):
        b0, b1, b2 = page[HEADER_BYTES + i * SAMPLE_BYTES: HEADER_BYTES + (i + 1) * SAMPLE_BYTES]
        cap["raw"].append(b0 | ((b1 & 0x0F) << 8))
        cap["valid"].append((b1 & 0x80) == 0)
        cap["tooth"].append(b2 & 0x3F)
        cap["phase_a"].append((b2 & 0x40) != 0)
    return cap


def build_page(raw, valid, tooth, phase_a, cycles, trigger_deg, rpm_first_x10, rpm_last_x10, state=3):
    """Monta uma página 0x0E (para o selftest e para capturas simuladas)."""
    n = len(raw)
    page = bytearray(HEADER_BYTES)
    page[0] = 1
    page[1] = state
    struct.pack_into("<H", page, 2, n)
    struct.pack_into("<H", page, 4, cycles * SAMPLES_PER_CYCLE)
    page[6] = cycles
    struct.pack_into("<I", page, 8, rpm_first_x10)
    struct.pack_into("<I", page, 12, rpm_last_x10)
    struct.pack_into("<H", page, 16, trigger_deg)
    struct.pack_into("<H", page, 18, SAMPLES_PER_CYCLE)
    for i in range(n):
        page += bytes((raw[i] & 0xFF, ((raw[i] >> 8) & 0x0F) | (0 if valid[i] else 0x80),
                       tooth[i] | (0x40 if phase_a[i] else 0)))
    return bytes(page)


# ── Análise ─────────────────────────────────────────────────────────────────────────────

def engine_angle(cap: dict, i: int) -> int:
    return (cap["tooth"][i] * 6 + (0 if cap["phase_a"][i] else 360) + cap["trigger_deg"]) % 720


def _solve(a, b):
    """Gauss com pivô parcial (sistemas pequenos)."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


def fit_harmonics(angles, y, harmonics):
    """Mínimos quadrados de y = c0 + Σ a_h cos(h θ) + b_h sin(h θ), θ em rad sobre 720° (h = ciclos por 720°)."""
    cols = [lambda t: 1.0]
    for h in harmonics:
        cols.append(lambda t, h=h: math.cos(h * t))
        cols.append(lambda t, h=h: math.sin(h * t))
    k = len(cols)
    ata = [[0.0] * k for _ in range(k)]
    atb = [0.0] * k
    for ang, v in zip(angles, y):
        t = math.radians(ang / 2.0)          # 720° → 2π
        row = [c(t) for c in cols]
        for i in range(k):
            atb[i] += row[i] * v
            for j in range(k):
                ata[i][j] += row[i] * row[j]
    x = _solve(ata, atb)
    out = {"mean": x[0]}
    for n, h in enumerate(harmonics):
        a, b = x[1 + 2 * n], x[2 + 2 * n]
        out[h] = (math.hypot(a, b), math.degrees(math.atan2(b, a)) * 2.0 / h % (720.0 / h))
    return out


def iir_driver(raw, step=3, den=10):
    """Reproduz o IIR de sensors.cpp (12 amostras por 58 dentes reais, passo de 3/10 com nudge ±1)."""
    out, filt, seeded, acc = [], 0, False, 0
    for r in raw:
        acc += 12
        if acc >= 58:
            acc -= 58
            if not seeded:
                filt, seeded = r, True
            else:
                d = r - filt
                s = int(d * step / den)       # divisão inteira truncando para zero, como em C
                if s == 0 and d != 0:
                    s = 1 if d > 0 else -1
                filt = max(0, min(4095, filt + s))
        out.append(filt)
    return out


def analyze(cap: dict, n_cyl: int = 4) -> dict:
    ok = [i for i in range(cap["count"]) if cap["valid"][i]]
    if len(ok) < SAMPLES_PER_CYCLE:
        raise ValueError("menos de um ciclo válido")
    ang = [engine_angle(cap, i) for i in ok]
    kpa = [cap["raw"][i] * KPA_PER_COUNT for i in ok]
    ev = n_cyl // 2 * 2                      # ciclos de ondulação por 720° (4 cil → 4)
    fit = fit_harmonics(ang, kpa, (ev, 2 * ev))
    mean = fit["mean"]
    # ondulação reconstruída (harmônicos do evento): pico a pico em kPa
    wave = []
    for a in range(0, 720, 2):
        t = math.radians(a / 2.0)
        v = 0.0
        for h in (ev, 2 * ev):
            amp, ph = fit[h]
            v += amp * math.cos(h * t - math.radians(ph * h / 2.0))
        wave.append(v)
    pp = max(wave) - min(wave)
    peak_deg = (wave.index(max(wave)) * 2) % (720 // ev)
    # balanço por cilindro: média da janela [TDC de admissão, +180°) menos a média geral
    span = 720 // n_cyl
    bal = {}
    for pos, cyl in enumerate(FIRING_ORDER[:n_cyl]):
        start = (pos * span + 360) % 720
        vals = [kpa[j] for j, a in enumerate(ang) if (a - start) % 720 < span]
        bal[cyl] = (sum(vals) / len(vals) - mean) if vals else float("nan")
    # ondulação que sobra na saída do IIR do driver, nos últimos ciclos (já assentado)
    iir = [v * KPA_PER_COUNT for v in iir_driver(cap["raw"])]
    tail = iir[-2 * SAMPLES_PER_CYCLE:]
    iir_pp = max(tail) - min(tail)
    rpm = (cap["rpm_first_x10"] + cap["rpm_last_x10"]) / 20.0
    return {
        "samples": len(ok), "invalid": cap["count"] - len(ok), "rpm": rpm, "map_mean_kpa": mean,
        "noise_kpa_rms": math.sqrt(sum((a - b) ** 2 for a, b in zip(kpa, _smooth(kpa, 9))) / len(kpa)),
        "ripple_pp_kpa": pp, "ripple_pp_pct": 100.0 * pp / mean if mean else float("nan"),
        "h_event": fit[ev], "h_2nd": fit[2 * ev], "peak_deg_in_event": peak_deg,
        "balance_kpa": bal,
        "iir_ripple_pp_kpa": iir_pp, "iir_ripple_pp_pct": 100.0 * iir_pp / mean if mean else float("nan"),
    }


def _smooth(y, w):
    h = w // 2
    return [sum(y[max(0, i - h): i + h + 1]) / len(y[max(0, i - h): i + h + 1]) for i in range(len(y))]


def report(r: dict) -> str:
    lines = [
        f"rpm {r['rpm']:.0f} | amostras {r['samples']} (inválidas {r['invalid']}) | MAP médio {r['map_mean_kpa']:.2f} kPa",
        f"ruído (rms vs média móvel de 9 dentes): {r['noise_kpa_rms']:.3f} kPa",
        f"ondulação de admissão: {r['ripple_pp_kpa']:.2f} kPa pp ({r['ripple_pp_pct']:.1f} % do MAP); "
        f"fundamental {r['h_event'][0]:.2f} kPa, 2º harmônico {r['h_2nd'][0]:.2f} kPa; pico a {r['peak_deg_in_event']}° "
        f"dentro do evento (ângulo de motor)",
        "balanço por cilindro (kPa): " + "  ".join(f"cil{c}: {v:+.2f}" for c, v in sorted(r["balance_kpa"].items())),
        f"ondulação residual após o IIR do driver: {r['iir_ripple_pp_kpa']:.2f} kPa pp ({r['iir_ripple_pp_pct']:.1f} % do MAP)",
    ]
    verdict = ("acima" if r["iir_ripple_pp_pct"] > RIPPLE_LIMIT_PCT else "abaixo")
    lines.append(f"critério ({RIPPLE_LIMIT_PCT:.1f} % do MAP após o IIR): este ponto está {verdict} do limite; "
                 "decidir sobre a grade inteira rpm × carga")
    return "\n".join(lines)


# ── Porta serial (protocolo legado: 'M' arma; 'r' lê a página 0x0E) ──────────────────────────

def _read_exact(ser, n, timeout=2.0):
    end, buf = time.time() + timeout, b""
    while len(buf) < n and time.time() < end:
        buf += ser.read(n - len(buf))
    return buf


def _read_page(ser, off, n):
    ser.reset_input_buffer()
    ser.write(bytes([ord("r"), 0x0E, off & 0xFF, off >> 8, n & 0xFF, n >> 8]))
    data = _read_exact(ser, n)
    if len(data) != n:
        raise IOError(f"leitura curta da página 0x0E ({len(data)}/{n})")
    return data


def capture(port: str, timeout_s: float = 90.0) -> bytes:
    import serial   # pyserial só é necessário com a placa
    ser = serial.Serial(port, 115200, timeout=0.2)
    time.sleep(0.2)
    ser.reset_input_buffer()
    ser.write(b"M")
    ack = _read_exact(ser, 1)
    if ack != b"\x00":
        raise IOError("a captura recusou o comando 'M' (já capturando?)")
    end = time.time() + timeout_s
    while time.time() < end:
        hdr = _read_page(ser, 0, HEADER_BYTES)
        if hdr[1] in (3, 4):
            break
        time.sleep(0.25)
    else:
        raise TimeoutError("captura não terminou: sem sync pleno com came confirmada?")
    count = struct.unpack_from("<H", hdr, 2)[0]
    total = HEADER_BYTES + count * SAMPLE_BYTES
    page, off = bytearray(), 0
    while off < total:
        n = min(256, total - off)
        page += _read_page(ser, off, n)
        off += n
    ser.close()
    return bytes(page)


# ── Autoteste (sem placa) ───────────────────────────────────────────────────────────────

def synth_capture(mean_kpa, amp_kpa, phase_deg, rpm, trigger_deg, balance=None, noise_counts=0, seed=1,
                  cycles=8, h2_kpa=0.0):
    """Captura sintética no formato do firmware. A ondulação tem 4 picos por 720° (pico em phase_deg
    dentro de cada evento de 180°, ângulo de motor); `balance` soma um deslocamento (kPa) à janela de cada cilindro."""
    import random
    rng = random.Random(seed)
    balance = balance or {}
    raw, valid, tooth, phase_a = [], [], [], []
    for _ in range(cycles):
        for rev in range(2):
            for t in range(58):
                eng = (t * 6 + (0 if rev == 0 else 360) + trigger_deg) % 720
                v = (mean_kpa + amp_kpa * math.cos(2.0 * math.pi * (eng - phase_deg) / 180.0)
                     + h2_kpa * math.cos(2.0 * math.pi * 2.0 * (eng - phase_deg) / 180.0))
                for pos, cyl in enumerate(FIRING_ORDER):
                    if (eng - (pos * 180 + 360) % 720) % 720 < 180:
                        v += balance.get(cyl, 0.0)
                c = int(round(v / KPA_PER_COUNT + (rng.gauss(0, noise_counts) if noise_counts else 0.0)))
                raw.append(max(0, min(4095, c)))
                valid.append(True)
                tooth.append(t)
                phase_a.append(rev == 0)
    rpm_x10 = int(rpm * 10)
    return build_page(raw, valid, tooth, phase_a, cycles, trigger_deg, rpm_x10, rpm_x10)


def stim_capture(base_kpa, amp_kpa_x10, phase_deg, rpm, trigger_deg, lag_teeth=0, cycles=8):
    """Reproduz o comando MAPRIP do tools/stm32_bench: o DAC recebe, na subida de cada dente, o código
    base + round(amp·cos(2π(6k − fase)/180)), k = dente % 30; a ECU lê o dente `lag_teeth` atrás."""
    base = int(base_kpa * 4095 / 300)
    amp = amp_kpa_x10 * 4095 // 3000
    amp = min(amp, base, 4095 - base)
    tab = [int(round(amp * math.cos(2.0 * math.pi * (k * 6 - phase_deg % 180) / 180.0))) for k in range(30)]
    dac = []                               # código do DAC por posição de dente, ciclo de 2 voltas
    for rev in range(2):
        for t in range(58):
            dac.append(min(4095, max(0, base + tab[t % 30])))
    raw, valid, tooth, phase_a = [], [], [], []
    for _ in range(cycles):
        for pos in range(116):
            raw.append(dac[(pos - lag_teeth) % 116])
            valid.append(True)
            tooth.append(pos % 58)
            phase_a.append(pos < 58)
    return build_page(raw, valid, tooth, phase_a, cycles, trigger_deg, int(rpm * 10), int(rpm * 10))


def selftest() -> int:
    fails = []

    def check(name, ok, detail=""):
        if not ok:
            fails.append(f"{name} {detail}")

    # Formato: o mesmo vetor que o teste de host do firmware confere (1000 + n, dente 0 fase A, ...).
    page = build_page([1000, 1001], [True, False], [0, 1], [True, True], 1, 636, 20000, 20001)
    check("header[0]", page[0] == 1)
    check("sample0", page[24:27] == bytes((1000 & 0xFF, (1000 >> 8) & 0x0F, 0x40)), repr(page[24:27]))
    check("sample1 inválida", page[28] & 0x80 == 0x80)
    c = parse_page(page)
    check("parse", c["raw"] == [1000, 1001] and c["valid"] == [True, False] and c["trigger_deg"] == 636)

    # Recupera amplitude e fase impostas, com offsets de gatilho diferentes e ruído de ADC.
    for trig in (0, 84, 636):
        for phase in (10.0, 70.0, 130.0):
            cap = parse_page(synth_capture(50.0, 2.5, phase, 2000.0, trig, noise_counts=2.0))
            r = analyze(cap)
            amp = r["h_event"][0]
            ph = r["h_event"][1] % 180.0
            err = abs((ph - phase + 90.0) % 180.0 - 90.0)
            check(f"amplitude trig={trig} fase={phase}", abs(amp - 2.5) < 0.15, f"{amp:.3f}")
            check(f"fase trig={trig} fase={phase}", err < 4.0, f"{ph:.1f} vs {phase}")
            check(f"média trig={trig}", abs(r["map_mean_kpa"] - 50.0) < 0.2, f"{r['map_mean_kpa']:.2f}")
            check(f"pp trig={trig}", abs(r["ripple_pp_kpa"] - 5.0) < 0.5, f"{r['ripple_pp_kpa']:.2f}")

    # Balanço por cilindro: deslocamentos por janela de admissão são recuperados.
    cap = parse_page(synth_capture(50.0, 0.0, 0.0, 2000.0, 636, balance={0: 0.0, 1: 1.0, 2: -1.0, 3: 0.0},
                                   noise_counts=1.0))
    r = analyze(cap)
    check("balanço cil1", abs(r["balance_kpa"][1] - 1.0) < 0.15, f"{r['balance_kpa'][1]:.2f}")
    check("balanço cil2", abs(r["balance_kpa"][2] + 1.0) < 0.15, f"{r['balance_kpa'][2]:.2f}")
    check("balanço cil0", abs(r["balance_kpa"][0]) < 0.15, f"{r['balance_kpa'][0]:.2f}")

    # Sem ondulação: ondulação ~0 e IIR sem resíduo.
    r = analyze(parse_page(synth_capture(40.0, 0.0, 0.0, 3000.0, 100, noise_counts=1.0)))
    check("sem ondulação", r["ripple_pp_kpa"] < 0.3, f"{r['ripple_pp_kpa']:.2f}")

    # O IIR (α 3/10 a cada 30°) deixa só uma fração da ondulação de 180°: resíduo < pp bruto.
    cap = parse_page(synth_capture(50.0, 2.5, 40.0, 2000.0, 0))
    r = analyze(cap)
    check("IIR atenua a ondulação", 0.0 < r["iir_ripple_pp_kpa"] < 0.6 * r["ripple_pp_kpa"],
          f"{r['iir_ripple_pp_kpa']:.2f} vs {r['ripple_pp_kpa']:.2f}")

    # Gerador do stm32_bench (MAPRIP): a fase recuperada no ângulo de motor é fase + gatilho; uma conversão
    # um dente atrasada (6°) desloca a fase recuperada em +6°. É assim que a bancada mede o alinhamento.
    for trig in (0, 636):
        for lag in (0, 1):
            r = analyze(parse_page(stim_capture(50.0, 30, 70.0, 3000.0, trig, lag_teeth=lag)))
            ph = r["h_event"][1] % 180.0
            want = (70.0 + trig + 6.0 * lag) % 180.0
            err = abs((ph - want + 90.0) % 180.0 - 90.0)
            check(f"MAPRIP fase trig={trig} lag={lag}", err < 2.0, f"{ph:.1f} vs {want:.1f}")
            check(f"MAPRIP amplitude trig={trig} lag={lag}", abs(r["h_event"][0] - 3.0) < 0.2,
                  f"{r['h_event'][0]:.2f}")

    if fails:
        print("map_capture selftest: FALHOU")
        for f in fails:
            print("  -", f)
        return 1
    print("map_capture selftest: OK")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture", help="arma, espera, lê e analisa (precisa da placa)")
    c.add_argument("--port", default="/dev/ttyACM0")
    c.add_argument("--out", required=True)
    a = sub.add_parser("analyze", help="analisa um arquivo salvo")
    a.add_argument("file")
    sub.add_parser("selftest", help="valida o analisador com capturas sintéticas")
    args = ap.parse_args(argv)
    if args.cmd == "selftest":
        return selftest()
    if args.cmd == "capture":
        page = capture(args.port)
        with open(args.out, "wb") as f:
            f.write(page)
    else:
        with open(args.file, "rb") as f:
            page = f.read()
    cap = parse_page(page)
    print(f"estado {STATES.get(cap['state'], cap['state'])}, {cap['count']} amostras, gatilho {cap['trigger_deg']}°")
    print(report(analyze(cap)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
