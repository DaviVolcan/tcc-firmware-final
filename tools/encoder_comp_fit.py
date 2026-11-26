#!/usr/bin/env python3
"""Ajusta e confere a compensacao periodica do encoder a partir de uma captura CSV."""
import argparse
import datetime
import filecmp
import glob
import os
import shutil
import sys

import numpy as np

POLE_PAIRS = 15
STATE_RUN = 2
TICK_HZ = 8000.0
LIVE_RATE_HZ = 1000.0
SETTLE_S = 0.5
TAIL_S = 0.125
SPEED_TOL = 2.0


MIN_RATE_FRACTION = 0.90
MIN_TURNS = 5.0
MAX_DIRECTION_RMS_DEG = 0.30
MAX_HALVES_RMS_DEG = 0.10
MIN_RAW_PP_DEG = 0.50
MAX_CHECK_PP_DEG = 0.50
MAX_LOAD_ANGLE_DEG = 75.0
MAX_OFFSET_DIFF_DEG = 1.0
MAX_BOOT_DIFF_DEG = 15.0
OFFSET_MACRO = "ENCODER_ANGLE_ELEC_OFFSET_RAD"

DEFAULT_OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "..", "Core", "Inc", "encoder_angle_coeffs.h")
GRID = np.linspace(0.0, 2.0 * np.pi, 721)


def load(path):

    with open(path) as f:
        header = [h.replace("rtt/", "") for h in f.readline().strip().split(",")]
    data = np.genfromtxt(path, delimiter=",", skip_header=1, invalid_raise=False)
    need = ("seq", "state", "encAngle", "thetaCmdRad", "encErrCount")
    missing = [n for n in need if n not in header]
    if missing:
        raise ValueError("colunas ausentes: " + ", ".join(missing))
    col = {n: data[:, header.index(n)] for n in need}
    if "thetaEncElecRad" in header:
        col["thetaEncElecRad"] = data[:, header.index("thetaEncElecRad")]
    keep = ~np.isnan(col["encAngle"]) & ~np.isnan(col["thetaCmdRad"]) & (col["state"] == STATE_RUN)
    col = {n: v[keep] for n, v in col.items()}
    _, first = np.unique(col["seq"], return_index=True)
    return {n: v[first] for n, v in col.items()}


def curve(coeffs):

    return sum(c[0] * np.cos((k + 1) * GRID) + c[1] * np.sin((k + 1) * GRID)
               for k, c in enumerate(coeffs))


def design(t, angle, harmonics):
    cols = [np.ones_like(t), t - t.mean()]
    for k in list(range(1, harmonics + 1)) + [POLE_PAIRS, 2 * POLE_PAIRS]:
        cols += [np.cos(k * angle), np.sin(k * angle)]
    return np.column_stack(cols)


def fit_direction(t, enc, cmd, harmonics):


    enc_unwrapped = np.unwrap(enc)
    err = enc_unwrapped - cmd / POLE_PAIRS
    a = design(t, enc, harmonics)
    sol = np.linalg.lstsq(a, err, rcond=None)[0]
    coeffs = sol[2:2 + 2 * harmonics].reshape(harmonics, 2)
    half = len(t) // 2
    halves = [np.linalg.lstsq(a[s], err[s], rcond=None)[0][2:2 + 2 * harmonics].reshape(harmonics, 2)
              for s in (slice(0, half), slice(half, None))]
    return {
        "coeffs": coeffs,
        "n": len(t),
        "turns": abs(enc_unwrapped[-1] - enc_unwrapped[0]) / (2.0 * np.pi),
        "residual_rms": float((err - a @ sol).std()),
        "halves_rms": float((curve(halves[0]) - curve(halves[1])).std()),
        "pp": float(np.ptp(curve(coeffs))),
        "enc": enc,
        "cmd": cmd,
    }


def elec_offset(dirs, coeffs):



    phase = {}
    for name, d in dirs.items():
        enc = d["enc"]
        if coeffs is not None:
            enc = enc - sum(c[0] * np.cos((k + 1) * enc) + c[1] * np.sin((k + 1) * enc)
                            for k, c in enumerate(coeffs))
        phase[name] = np.angle(np.mean(np.exp(1j * (POLE_PAIRS * enc - d["cmd"]))))
    mid = np.angle(np.exp(1j * phase["+"]) + np.exp(1j * phase["-"]))
    load = abs(np.angle(np.exp(1j * (phase["+"] - phase["-"])))) / 2.0
    return float((mid - np.pi / 2.0) % (2.0 * np.pi)), float(load)


def analyze(col, harmonics, speed):

    t = (col["seq"] - col["seq"][0]) / TICK_HZ
    cmd = np.unwrap(col["thetaCmdRad"])
    omega_cmd = np.gradient(cmd, t)
    span = t[-1] - t[0]
    rate = (len(t) - 1) / (span * LIVE_RATE_HZ) if span > 0 else 0.0
    enc_errors = col["encErrCount"][-1] - col["encErrCount"][0]
    out = {}
    for name, sign in (("+", 1.0), ("-", -1.0)):
        idx = np.where(np.abs(omega_cmd - sign * speed) < SPEED_TOL)[0]
        if len(idx) < 2:
            continue
        sel = idx[(t[idx] >= t[idx[0]] + SETTLE_S) & (t[idx] <= t[idx[-1]] - TAIL_S)]
        if len(sel) < 20 * harmonics:
            continue
        out[name] = fit_direction(t[sel], col["encAngle"][sel], cmd[sel], harmonics)
    return out, rate, enc_errors


def archive(src, directory, suffix):



    day = datetime.date.fromtimestamp(os.path.getmtime(src)).isoformat()
    existing = sorted(glob.glob(os.path.join(directory, day + "-encoder-vf-malha-aberta-*.csv")))
    for path in existing:
        if filecmp.cmp(src, path, shallow=False):
            return path
    dst = os.path.join(directory, "%s-encoder-vf-malha-aberta-%d%s.csv"
                       % (day, len(existing) + 1, suffix))
    shutil.copyfile(src, dst)
    print("Captura arquivada em " + os.path.normpath(dst))
    return dst


def boot_offset_problem(col, offset):




    if "thetaEncElecRad" not in col:
        return None
    ok = ~np.isnan(col["thetaEncElecRad"])
    boot = np.angle(np.mean(np.exp(1j * (POLE_PAIRS * col["encAngle"][ok]
                                         - col["thetaEncElecRad"][ok]))))
    diff = deg(np.angle(np.exp(1j * (offset - boot))))
    print("offset pela varredura do boot: %.1f graus (malha aberta - boot = %+.1f)"
          % (deg(boot % (2.0 * np.pi)), diff))
    if abs(diff) > MAX_BOOT_DIFF_DEG:
        return ("offset em malha aberta difere %.0f graus el da varredura do boot (maximo"
                " %.0f)" % (abs(diff), MAX_BOOT_DIFF_DEG))
    return None


def deg(x):
    return float(np.degrees(x))


def report(dirs, rate, enc_errors):
    print("RUN: %.0f %% dos registros esperados, erros do encoder: %d"
          % (100.0 * rate, enc_errors))
    for name in ("+", "-"):
        if name not in dirs:
            print("sentido %s: hold nao encontrado" % name)
            continue
        d = dirs[name]
        amp = np.degrees(np.hypot(d["coeffs"][:, 0], d["coeffs"][:, 1]))
        print("sentido %s: %d amostras, %.1f voltas | harmonicos p-p %.2f grau mec (%.0f el)"
              " | residuo %.3f rms | metades %.3f rms"
              % (name, d["n"], d["turns"], deg(d["pp"]), POLE_PAIRS * deg(d["pp"]),
                 deg(d["residual_rms"]), deg(d["halves_rms"])))
        print("   amplitude por harmonico (grau mec): "
              + " ".join("%d:%.3f" % (k + 1, a) for k, a in enumerate(amp)))


def common_problems(dirs, rate, enc_errors):
    problems = []
    if rate < MIN_RATE_FRACTION:
        problems.append("telemetria com perda (%.0f %% dos registros do RUN): reiniciar o PC e"
                        " capturar de novo" % (100.0 * rate))
    if enc_errors > 0:
        problems.append("%d erros de leitura do encoder durante o RUN" % enc_errors)
    for name in ("+", "-"):
        if name not in dirs:
            problems.append("sentido %s sem hold: o ensaio nao completou os dois sentidos, ou"
                            " --speed nao e' a velocidade do hold" % name)
        elif dirs[name]["turns"] < MIN_TURNS:
            problems.append("sentido %s com so' %.1f voltas (minimo %.0f): build sem o hold de"
                            " 8 s?" % (name, dirs[name]["turns"], MIN_TURNS))
    return problems


def header_text(coeffs, source, dirs, offset):
    mean_pp = deg(np.ptp(curve(coeffs)))
    amp = np.degrees(np.hypot(coeffs[:, 0], coeffs[:, 1]))
    top = int(np.argmax(amp))
    diff = deg((curve(dirs["+"]["coeffs"]) - curve(dirs["-"]["coeffs"])).std())
    residual = deg(max(dirs["+"]["residual_rms"], dirs["-"]["residual_rms"]))
    rows = "".join("        {%13.6ef, %13.6ef},         \\\n" % (a, b) for a, b in coeffs)
    return (
        "#ifndef ENCODER_ANGLE_COEFFS_H\n"
        "#define ENCODER_ANGLE_COEFFS_H\n"
        "\n"
        "#ifndef ENCODER_ANGLE_COMP_COEFFS\n"
        "#define ENCODER_ANGLE_COMP_COEFFS                 \\\n"
        "    {                                             \\\n"
        "%s"
        "    }\n"
        "#endif\n"
        "\n"
        "#ifndef %s\n"
        "#define %s %.6ff\n"
        "#endif\n"
        "\n"
        "#endif\n"
        % (rows, OFFSET_MACRO, OFFSET_MACRO, offset))


def offset_in_header(path):

    try:
        with open(path) as f:
            for line in f:
                parts = line.split()
                if len(parts) == 3 and parts[0] == "#define" and parts[1] == OFFSET_MACRO:
                    return float(parts[2].rstrip("f"))
    except (OSError, ValueError):
        pass
    return None


def run_fit(args):
    col = load(args.csv)
    dirs, rate, enc_errors = analyze(col, args.harmonics, args.speed)
    report(dirs, rate, enc_errors)
    problems = common_problems(dirs, rate, enc_errors)
    coeffs = None
    if "+" in dirs and "-" in dirs:
        coeffs = (dirs["+"]["coeffs"] + dirs["-"]["coeffs"]) / 2.0
        diff = deg((curve(dirs["+"]["coeffs"]) - curve(dirs["-"]["coeffs"])).std())
        pp = deg(np.ptp(curve(coeffs)))
        print("media dos dois sentidos: %.2f graus mec p-p (%.0f el); sentidos diferem %.3f rms"
              % (pp, POLE_PAIRS * pp, diff))
        if diff > MAX_DIRECTION_RMS_DEG:
            problems.append("os dois sentidos diferem %.2f grau mec rms (maximo %.2f)"
                            % (diff, MAX_DIRECTION_RMS_DEG))
        for name in ("+", "-"):
            if deg(dirs[name]["halves_rms"]) > MAX_HALVES_RMS_DEG:
                problems.append("sentido %s nao repete entre as duas metades (%.2f grau mec rms)"
                                % (name, deg(dirs[name]["halves_rms"])))
        if pp < MIN_RAW_PP_DEG:
            problems.append("erro de so' %.2f grau mec p-p: a captura parece feita com a"
                            " compensacao ligada (para conferir o residuo, usar --check)" % pp)
        offset, load_angle = elec_offset(dirs, coeffs)
        print("offset eletrico: %.1f graus (%.4f rad); angulo de carga %.1f graus el"
              % (deg(offset), offset, deg(load_angle)))
        if deg(load_angle) > MAX_LOAD_ANGLE_DEG:
            problems.append("angulo de carga de %.0f graus el (maximo %.0f): rotor quase"
                            " perdendo o sincronismo, offset nao confiavel"
                            % (deg(load_angle), MAX_LOAD_ANGLE_DEG))
        boot_problem = boot_offset_problem(col, offset)
        if boot_problem:
            problems.append(boot_problem)
    for p in problems:
        print("REPROVADO: " + p)
    if coeffs is None or (problems and not args.force):
        print("Coeficientes NAO gravados.")
        return 1
    if args.dry_run:
        print("--dry-run: nada gravado.")
        return 0
    source = archive(args.csv, args.archive, "") if args.archive else args.csv
    out = os.path.normpath(args.out)
    with open(out, "w") as f:
        f.write(header_text(coeffs, source, dirs, offset))
    print("Coeficientes gravados em %s%s" % (out, " (--force)" if problems else ""))
    print("Proximo passo: gravar com o perfil EncoderCalibCheck, capturar de novo e conferir"
          " (alvo encoder_comp_check ou --check).")
    return 0


def run_check(args):
    col = load(args.csv)
    dirs, rate, enc_errors = analyze(col, args.harmonics, args.speed)
    report(dirs, rate, enc_errors)
    problems = common_problems(dirs, rate, enc_errors)
    for name in ("+", "-"):
        if name in dirs and deg(dirs[name]["pp"]) > MAX_CHECK_PP_DEG:
            problems.append("sentido %s com residuo de %.2f grau mec p-p (maximo %.2f): a"
                            " compensacao esta' desligada ou os coeficientes sao de outra"
                            " montagem" % (name, deg(dirs[name]["pp"]), MAX_CHECK_PP_DEG))
    for p in problems:
        print("REPROVADO: " + p)
    if "+" in dirs and "-" in dirs:
        offset, load_angle = elec_offset(dirs, None)
        stored = offset_in_header(args.out)
        if stored is None:
            problems.append("offset eletrico nao encontrado em %s" % os.path.normpath(args.out))
        else:
            diff = deg(np.angle(np.exp(1j * (offset - stored))))
            print("offset eletrico: %.1f graus nesta captura, %.1f gravado (diferenca %+.2f)"
                  % (deg(offset), deg(stored), diff))
            if abs(diff) > MAX_OFFSET_DIFF_DEG:
                problems.append("offset difere %.1f graus el do gravado (maximo %.1f)"
                                % (abs(diff), MAX_OFFSET_DIFF_DEG))
        boot_problem = boot_offset_problem(col, offset)
        if boot_problem:
            problems.append(boot_problem)
    if any(deg(d["pp"]) > MAX_CHECK_PP_DEG for d in dirs.values()):
        print("Se esta captura foi feita com o perfil EncoderCalib (medicao, compensacao"
              " desligada), o alvo certo e' encoder_comp_fit, nao encoder_comp_check.")
    if problems and not args.force:
        return 1
    if not problems:
        print("APROVADO: residuo dentro de %.2f grau mec p-p nos dois sentidos."
              % MAX_CHECK_PP_DEG)
        if args.archive:
            archive(args.csv, args.archive, "-compensado")
        print("Proximo passo: voltar ao perfil Debug e gravar.")
    return 0


def synthetic(coeffs, lag, loss=0.0, seed=1, offset=1.1):


    rng = np.random.default_rng(seed)
    seq = np.arange(0, int(18.0 * TICK_HZ), 8, dtype=float)
    t = seq / TICK_HZ
    omega = np.interp(t, [0.0, 0.5, 8.5, 9.5, 17.5, 18.0], [0.0, 100.0, 100.0, -100.0, -100.0, 0.0])
    cmd = np.cumsum(omega) * (t[1] - t[0])

    true = (cmd + offset + np.pi / 2.0) / POLE_PAIRS - lag * np.sign(omega)
    read = true.copy()
    for _ in range(20):
        read = true + sum(c[0] * np.cos((k + 1) * read) + c[1] * np.sin((k + 1) * read)
                          for k, c in enumerate(coeffs))
    read += rng.normal(0.0, 1.5e-3, len(t))
    keep = rng.random(len(t)) >= loss
    return {"seq": seq[keep], "state": np.full(keep.sum(), float(STATE_RUN)),
            "encAngle": np.mod(read, 2.0 * np.pi)[keep],
            "thetaCmdRad": np.mod(cmd, 2.0 * np.pi)[keep],
            "encErrCount": np.zeros(keep.sum())}


def selftest():
    truth = np.array([[3e-3, -2e-3], [-8e-4, -7e-4], [-1e-3, 5e-3],
                      [-6e-3, 1.4e-2], [-8e-4, -1e-3], [7e-4, 1.5e-3]])
    dirs, rate, enc_errors = analyze(synthetic(truth, lag=0.004), 6, 100.0)
    assert not common_problems(dirs, rate, enc_errors), common_problems(dirs, rate, enc_errors)
    got = (dirs["+"]["coeffs"] + dirs["-"]["coeffs"]) / 2.0
    assert np.abs(got - truth).max() < 2e-4, np.abs(got - truth).max()
    assert dirs["+"]["turns"] > 7.0 and dirs["-"]["turns"] > 7.0
    offset, load_angle = elec_offset(dirs, got)
    assert abs(deg(offset - 1.1)) < 0.5, deg(offset)
    assert abs(deg(load_angle) - deg(0.004 * POLE_PAIRS)) < 1.0, deg(load_angle)

    dirs, rate, enc_errors = analyze(synthetic(truth, lag=0.004, loss=0.6), 6, 100.0)
    assert any("perda" in p for p in common_problems(dirs, rate, enc_errors))

    dirs, rate, enc_errors = analyze(synthetic(truth * 0.0, lag=0.004), 6, 100.0)
    assert max(deg(d["pp"]) for d in dirs.values()) < MAX_CHECK_PP_DEG
    print("encoder_comp_fit selftest: OK")
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--harmonics", type=int, default=6)
    ap.add_argument("--speed", type=float, default=100.0)
    ap.add_argument("--out", default=DEFAULT_OUT)
    ap.add_argument("--archive", metavar="DIR")
    args = ap.parse_args()
    if args.selftest:
        return selftest()
    if not args.csv:
        ap.error("informe o CSV da captura")
    if not os.path.isfile(args.csv):
        print("REPROVADO: captura nao encontrada: %s (exportar no PlotJuggler antes)" % args.csv)
        return 1
    return run_check(args) if args.check else run_fit(args)


if __name__ == "__main__":
    sys.exit(main())
