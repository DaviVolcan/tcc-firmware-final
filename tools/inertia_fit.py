#!/usr/bin/env python3
"""Ajusta a inercia e o atrito do motor a partir de uma ou mais capturas CSV."""
import argparse
import csv
import datetime
import filecmp
import glob
import math
import os
import shutil
import random
import statistics
import sys

POLE_PAIRS = 15
LAMBDA_M_WB = 0.0221
KT = 1.5 * POLE_PAIRS * LAMBDA_M_WB
HALF_WINDOW_S = 0.025
OMEGA_MIN = 1.0
STATE_RUN = 2


def load(path):

    rows = []
    with open(path, newline="") as f:
        for raw in csv.DictReader(f):
            row = {}
            for k, v in raw.items():
                key = k.replace("rtt/", "")
                if key == "time":
                    key = "t"
                row[key] = v
            try:
                if int(float(row.get("state") or -1)) != STATE_RUN or not row.get("vbus"):
                    continue
                rows.append((float(row["t"]), float(row["encAngle"]),
                             float(row["measuredQ"]), float(row["iqRef"])))
            except (KeyError, ValueError):
                continue
    rows.sort()
    return rows


def unwrap(angles):
    out, off, prev = [], 0.0, None
    for a in angles:
        if prev is not None:
            d = a - prev
            if d > math.pi:
                off -= 2 * math.pi
            elif d < -math.pi:
                off += 2 * math.pi
        out.append(a + off)
        prev = a
    return out


def quad_fit(ts, ys, tc):

    s = [0.0] * 5
    r = [0.0] * 3
    for t, y in zip(ts, ys):
        x = t - tc
        p = 1.0
        for k in range(5):
            if k < 3:
                r[k] += y * p
            s[k] += p
            p *= x
    m = [[s[0], s[1], s[2]], [s[1], s[2], s[3]], [s[2], s[3], s[4]]]
    sol = solve3(m, r)
    return sol[1], 2.0 * sol[2]


def solve3(m, r):
    a = [row[:] + [v] for row, v in zip(m, r)]
    for i in range(3):
        p = max(range(i, 3), key=lambda k: abs(a[k][i]))
        a[i], a[p] = a[p], a[i]
        for k in range(i + 1, 3):
            f = a[k][i] / a[i][i]
            for j in range(i, 4):
                a[k][j] -= f * a[i][j]
    x = [0.0] * 3
    for i in (2, 1, 0):
        x[i] = (a[i][3] - sum(a[i][j] * x[j] for j in range(i + 1, 3))) / a[i][i]
    return x


def samples(rows):

    ts = [r[0] for r in rows]
    th = unwrap([r[1] for r in rows])
    refs = [r[3] for r in rows]
    out = []
    j0 = 0
    for i, tc in enumerate(ts):
        while ts[j0] < tc - HALF_WINDOW_S:
            j0 += 1
        j1 = i
        while j1 + 1 < len(ts) and ts[j1 + 1] <= tc + HALF_WINDOW_S:
            j1 += 1
        if tc - ts[j0] < 0.8 * HALF_WINDOW_S or ts[j1] - tc < 0.8 * HALF_WINDOW_S:
            continue
        if any(abs(refs[k] - refs[i]) > 1e-6 for k in range(j0, j1 + 1)):
            continue
        omega, alfa = quad_fit(ts[j0:j1 + 1], th[j0:j1 + 1], tc)
        if abs(omega) < OMEGA_MIN:
            continue
        out.append((omega, alfa, rows[i][2], refs[i]))
    return out


def fit(points):



    m = [[0.0] * 3 for _ in range(3)]
    r = [0.0] * 3
    for omega, alfa, _, iq_ref in points:
        x = (KT * iq_ref, omega, 1.0 if omega > 0 else -1.0)
        for a in range(3):
            r[a] += x[a] * alfa
            for b in range(3):
                m[a][b] += x[a] * x[b]
    a, b, c = solve3(m, r)
    j, bv, tc = 1.0 / a, -b / a, -c / a
    res = [KT * ref - (j * al + bv * om + tc * (1 if om > 0 else -1)) for om, al, _, ref in points]
    rms = math.sqrt(sum(e * e for e in res) / len(res))
    return j, bv, tc, rms


def analyze(path):
    pts = samples(load(path))
    if len(pts) < 50:
        print(f"{path}: amostras insuficientes ({len(pts)}) - o CSV e' de um ensaio INERTIA?")
        return None
    res = {}
    for name, sel in (("+", lambda p: p[0] > 0), ("-", lambda p: p[0] < 0), ("ambos", lambda p: True)):
        sub = [p for p in pts if sel(p)]
        acc = sum(1 for p in sub if abs(p[3]) > 1e-6)
        if len(sub) < 50 or acc < 20 or len(sub) - acc < 20:
            res[name] = None
            continue
        res[name] = fit(sub)
    print(f"{path}")
    print(f"  {'sentido':>8} {'J (kg.m2)':>11} {'B (N.m.s/rad)':>14} {'Tc (N.m)':>9} {'resid (N.m)':>12}")
    for name, r in res.items():
        if r is None:
            print(f"  {name:>8}   -- faltam amostras de aceleracao ou de roda solta")
        else:
            print(f"  {name:>8} {r[0]:11.5f} {r[1]:14.5f} {r[2]:9.4f} {r[3]:12.4f}")
    return res["ambos"]


def capture_info(path):



    seqs, pulse = [], []
    amps = 0.0
    with open(path, newline="") as f:
        for raw in csv.DictReader(f):
            row = {k.replace("rtt/", ""): v for k, v in raw.items()}
            try:
                if int(float(row.get("state") or -1)) != STATE_RUN or not row.get("vbus"):
                    continue
                seq, ref = float(row["seq"]), float(row["iqRef"])
            except (KeyError, ValueError):
                continue
            seqs.append(seq)
            amps = max(amps, abs(ref))
            if ref > 1e-6:
                pulse.append(seq)
    if len(seqs) < 2:
        return 0.0, 0.0, 0
    seqs = sorted(set(seqs))
    rate = len(seqs) / ((seqs[-1] - seqs[0]) / 8.0 + 1.0)
    ms = int(round((max(pulse) - min(pulse)) / 8.0 + 1.0)) if pulse else 0
    return rate, amps, ms


def run_round(path, directory, label):
    if not os.path.isfile(path):
        print(f"REPROVADO: captura nao encontrada: {path} (exportar no PlotJuggler antes)")
        return 1
    rate, amps, ms = capture_info(path)
    print(f"RUN: {100 * rate:.0f} % dos registros esperados; pulso de {amps:g} A por {ms} ms")
    if rate < 0.90:
        print("REPROVADO: telemetria com perda - reiniciar o PC e capturar de novo")
        return 1
    if amps <= 0.0 or ms <= 0:
        print("REPROVADO: sem pulso de iq no RUN - o CSV e' de um ensaio INERTIA?")
        return 1
    day = datetime.date.fromtimestamp(os.path.getmtime(path)).isoformat()
    stem = f"{day}-inertia-{amps:g}A-{ms}ms" + (f"-{label}" if label else "")
    rounds = sorted(glob.glob(os.path.join(directory, stem + "-rodada*.csv")))
    if not any(filecmp.cmp(path, r, shallow=False) for r in rounds):
        if analyze(path) is None:
            print("REPROVADO: captura nao arquivada")
            return 1
        dst = os.path.join(directory, f"{stem}-rodada{len(rounds) + 1}.csv")
        shutil.copyfile(path, dst)
        rounds.append(dst)
        print(f"Captura arquivada em {os.path.normpath(dst)}\n")
    else:
        print("Captura ja' arquivada (exportar a rodada nova no PlotJuggler antes).\n")
    print(f"=== {len(rounds)} rodada(s) de {stem} ===")
    summarize([r for r in (analyze(p) for p in rounds) if r is not None])
    return 0


def summarize(results):
    if len(results) < 2:
        return
    js = [r[0] for r in results]
    tcs = [r[2] for r in results]
    mean = statistics.mean(js)
    dev = (max(js) - min(js)) / mean
    print(f"\nRepetibilidade: J medio {mean:.5f} kg.m2, desvio padrao "
          f"{statistics.stdev(js):.5f}, faixa {100 * dev:.1f} % "
          f"({'atende' if dev < 0.20 else 'NAO atende'} o criterio de 20 %)")
    print(f"Atrito seco medio {statistics.mean(tcs):.4f} N.m "
          f"(de {min(tcs):.4f} a {max(tcs):.4f})")


def selftest():
    j_true, b_true, tc_true, iq_a = 0.0055, 0.002, 0.08, 0.5
    rnd = random.Random(1)
    rows = []
    dt = 1e-4
    omega = theta = t = 0.0
    plan = [(0.3, 0.0), (0.6, iq_a), (4.0, 0.0), (0.6, -iq_a), (4.0, 0.0)]
    t_end = 0.0
    k = 0
    for dur, iq in plan:
        t_end += dur
        while t < t_end:
            tf = b_true * omega + (tc_true * (1 if omega > 0 else -1) if abs(omega) > 0.05 else 0.0)
            torque = KT * iq - tf
            if iq == 0.0 and abs(omega) <= 0.05:
                omega = 0.0
            else:
                omega += torque / j_true * dt
            theta += omega * dt
            t += dt
            k += 1
            if k % 10 == 0:
                ang = (theta + rnd.gauss(0, 1.5e-3)) % (2 * math.pi)
                rows.append((t, ang, iq + rnd.gauss(0, 0.05), iq))
    pts = samples(rows)
    j, b, tc, _ = fit(pts)
    assert abs(j - j_true) / j_true < 0.05, (j, b, tc)
    assert abs(tc - tc_true) / tc_true < 0.15, (j, b, tc)
    print(f"inertia_fit selftest: OK (J={j:.5f} kg.m2, B={b:.5f}, Tc={tc:.4f} N.m)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="*")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--half-window", type=float, default=0.025,
                    help="meia-janela do ajuste local de omega/alfa, em s (padrao 0,025; "
                         "use ~0,01 com aceleracoes curtas, ex.: 5 A por 60 ms)")
    ap.add_argument("--round", metavar="DIR",
                    help="confere a captura, arquiva em DIR como rodada nova e ajusta "
                         "todas as rodadas do dia")
    ap.add_argument("--label", default="", help="texto extra no nome da rodada (ex.: sem-pneu)")
    args = ap.parse_args()
    globals()["HALF_WINDOW_S"] = args.half_window
    if args.selftest:
        selftest()
        return 0
    if not args.csv:
        ap.error("informe o(s) CSV(s) ou --selftest")
    if args.round:
        return run_round(args.csv[0], args.round, args.label)
    summarize([r for r in (analyze(p) for p in args.csv) if r is not None])
    return 0


if __name__ == "__main__":
    sys.exit(main())
