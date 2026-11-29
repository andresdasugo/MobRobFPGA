#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
analyze_experiments.py - Analisis y comparacion de experimentos del robot ROB3D.

Lee uno o varios registros (del robot real, capturados con rover_logger.py, o del
simulador) y genera:
  * graficas comparativas (trayectorias, errores, comandos, orugas, PWM, indices),
  * una tabla resumen con los indices de desempeno (CSV y Markdown),
  * archivos CSV por experimento,
  * para el modo IDENT: el ajuste lineal PWM = off + gain*v (sugiere wh_ff_off y wh_ff_gain).

Uso:
    python analyze_experiments.py registro1.txt [registro2.txt ...] --out resultados
    python analyze_experiments.py registro.txt --exp 3 5 7     (solo esos experimentos)

Requisitos: Python 3.8+, numpy, matplotlib   (pip install numpy matplotlib)
"""
import argparse
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")                       # genera archivos sin abrir ventanas
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rover_log_parser import parse_log, export_csv   # noqa: E402

# Colores fijos por controlador (misma identidad en todas las figuras; paleta categorica
# validada para daltonismo, asignada en el orden fijo de los identificadores 0..4)
CTRL_COLORS = {
    "PID": "#257de0", "LYAPUNOV": "#f47230", "POLAR": "#00b894",
    "SMC": "#f2a600", "FUZZY": "#ee7fac",
}
LEFT_COLOR, RIGHT_COLOR = "#257de0", "#f47230"   # oruga izquierda / derecha
plt.rcParams.update({"figure.dpi": 110, "lines.linewidth": 1.8, "axes.grid": True, "grid.alpha": 0.3,
                     "axes.spines.top": False, "axes.spines.right": False,
                     "font.size": 9})


def arr(table, col):
    return np.asarray(table[col], dtype=float)


def color_of(exp, i):
    return CTRL_COLORS.get(exp.ctrl, plt.cm.tab10(i % 10))


def recompute_metrics(exp):
    """Recalcula los indices a partir de las muestras (verifica los valores de $SUM)."""
    t = exp.best_samples()
    if len(t) < 2:
        return {}
    dt = exp.period_ms / 1000.0
    tt = arr(t, "t_ms") / 1000.0
    rho, alpha = arr(t, "rho"), arr(t, "alpha")
    v, w = arr(t, "v"), arr(t, "w")
    pl, pr = arr(t, "pwm_l"), arr(t, "pwm_r")
    stage = arr(t, "stage")
    L = float(exp.params.get("track_eff", 0.372))
    tt1 = tt + dt
    return {
        "t_s": len(t) * dt,
        "iae": float(np.sum(np.abs(rho)) * dt),
        "ise": float(np.sum(rho ** 2) * dt),
        "itae": float(np.sum(tt1 * np.abs(rho)) * dt),
        "iae_alpha": float(np.sum(np.abs(alpha[stage == 0])) * dt),
        "eff_v": float(np.sum(v ** 2 + (w * L / 2) ** 2) * dt),
        "eff_pwm": float(np.sum((pl ** 2 + pr ** 2) / 255.0 ** 2) * dt),
        "tv_w": float(np.sum(np.abs(np.diff(w)))),
        "final_rho": float(rho[-1]),
        "final_eth_deg": float(np.degrees(arr(t, "eth")[-1])),
    }


def plot_trajectories(exps, path, title):
    fig, ax = plt.subplots(figsize=(6.2, 5.6))
    drawn_wp = False
    for i, e in enumerate(exps):
        t = e.best_samples()
        if not len(t):
            continue
        x, y = arr(t, "x"), arr(t, "y")
        ax.plot(x, y, color=color_of(e, i), lw=2, label=f"{e.ctrl} ({e.wheel})")
        th = arr(t, "th")
        step = max(1, len(x) // 12)
        ax.quiver(x[::step], y[::step], np.cos(th[::step]), np.sin(th[::step]),
                  color=color_of(e, i), scale=28, width=0.004, alpha=0.6)
        if e.waypoints and not drawn_wp:
            wx = [0.0] + [p[0] for p in e.waypoints]
            wy = [0.0] + [p[1] for p in e.waypoints]
            ax.plot(wx, wy, "k--", lw=0.8, alpha=0.5, label="ruta ideal")
            for p in e.waypoints:
                ax.annotate("", xy=(p[0] + 0.15 * math.cos(p[2]), p[1] + 0.15 * math.sin(p[2])),
                            xytext=(p[0], p[1]), arrowprops=dict(arrowstyle="->", color="k"))
                ax.plot(p[0], p[1], "k*" if p[3] else "ko", ms=9 if p[3] else 4)
            drawn_wp = True
    ax.plot(0, 0, "ks", ms=6, label="inicio")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_time_series(exps, path, title):
    fig, axs = plt.subplots(4, 1, figsize=(7.5, 8.2), sharex=True)
    for i, e in enumerate(exps):
        t = e.best_samples()
        if not len(t):
            continue
        tt = arr(t, "t_ms") / 1000.0
        c = color_of(e, i)
        axs[0].plot(tt, arr(t, "rho"), color=c, label=e.ctrl)
        axs[1].plot(tt, np.degrees(arr(t, "eth")), color=c)
        axs[2].plot(tt, arr(t, "v"), color=c)
        axs[3].plot(tt, arr(t, "w"), color=c)
    axs[0].set_ylabel("distancia rho [m]")
    axs[1].set_ylabel("error orient. [grados]")
    axs[2].set_ylabel("v [m/s]")
    axs[3].set_ylabel("w [rad/s]")
    axs[3].set_xlabel("tiempo [s]")
    axs[0].legend(fontsize=8, ncol=5)
    axs[0].set_title(title)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_wheels(exp, path):
    t = exp.best_samples()
    if not len(t):
        return
    tt = arr(t, "t_ms") / 1000.0
    fig, axs = plt.subplots(3, 1, figsize=(7.5, 6.4), sharex=True)
    axs[0].plot(tt, arr(t, "vl_ref"), "k--", lw=1, label="referencia")
    axs[0].plot(tt, arr(t, "vl"), color=LEFT_COLOR, label="medida")
    axs[0].set_ylabel("oruga izq. [m/s]")
    axs[0].legend(fontsize=8)
    axs[1].plot(tt, arr(t, "vr_ref"), "k--", lw=1)
    axs[1].plot(tt, arr(t, "vr"), color=RIGHT_COLOR)
    axs[1].set_ylabel("oruga der. [m/s]")
    axs[2].plot(tt, arr(t, "pwm_l"), color=LEFT_COLOR, label="PWM izq.")
    axs[2].plot(tt, arr(t, "pwm_r"), color=RIGHT_COLOR, label="PWM der.")
    axs[2].set_ylabel("PWM [-255..255]")
    axs[2].set_xlabel("tiempo [s]")
    axs[2].legend(fontsize=8)
    axs[0].set_title(f"Lazo de velocidad de orugas - {exp.label}")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def plot_metrics(exps, path, title):
    names = [f"{e.ctrl}\n#{e.id}" for e in exps]
    keys = [("t_s", "tiempo [s]"), ("iae", "IAE [m s]"), ("itae", "ITAE [m s^2]"),
            ("eff_v", "esfuerzo v,w"), ("tv_w", "variacion total w"),
            ("arrive_eth_deg", "|error orient. llegada| [grados]")]
    fig, axs = plt.subplots(2, 3, figsize=(9.5, 5.6))
    for ax, (k, lab) in zip(axs.flat, keys):
        vals = [abs(float(e.summary.get(k, float("nan")))) for e in exps]
        cols = [color_of(e, i) for i, e in enumerate(exps)]
        ax.bar(range(len(vals)), vals, color=cols)
        ax.set_xticks(range(len(vals)))
        ax.set_xticklabels(names, fontsize=7)
        ax.set_title(lab, fontsize=9)
        for j, v in enumerate(vals):
            if not math.isnan(v):
                ax.text(j, v, f"{v:.2f}", ha="center", va="bottom", fontsize=7)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def analyze_ident(exp, path):
    """Ajuste de la curva estatica PWM vs velocidad a partir del modo IDENT."""
    t = exp.best_samples()
    tt = arr(t, "t_ms") / 1000.0
    step = float(exp.params.get("id_step_s", 1.5))
    pwm_l, pwm_r = arr(t, "pwm_l"), arr(t, "pwm_r")
    vl, vr = arr(t, "vl"), arr(t, "vr")
    # se toma la segunda mitad de cada escalon (regimen permanente)
    phase = (tt % step) / step
    mask = (phase > 0.55) & (np.abs(pwm_l) > 1)
    res = {}
    fig, ax = plt.subplots(figsize=(6, 4.2))
    for name, p, v, c in (("izq", pwm_l, vl, LEFT_COLOR), ("der", pwm_r, vr, RIGHT_COLOR)):
        P, V = np.abs(p[mask]), np.abs(v[mask])
        moving = V > 0.02
        ax.scatter(V, P, s=8, color=c, alpha=0.5, label=f"oruga {name}")
        if moving.sum() >= 4:
            gain, off = np.polyfit(V[moving], P[moving], 1)
            res[name] = (off, gain)
            vv = np.linspace(0, V.max() * 1.05, 10)
            ax.plot(vv, off + gain * vv, color=c, lw=1.5,
                    label=f"{name}: PWM = {off:.1f} + {gain:.0f} v")
    ax.set_xlabel("|velocidad medida| [m/s]")
    ax.set_ylabel("|PWM|")
    ax.set_title("Identificacion de la curva estatica del motor (modo IDENT)")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return res


def plot_odometry_truth(log, exps, path):
    tr = log.truth
    if not len(tr):
        return False
    tt = arr(tr, "t_ms")
    fig, ax = plt.subplots(figsize=(6, 5.4))
    for i, e in enumerate(exps):
        t = e.best_samples()
        if not len(t):
            continue
        t_abs = arr(t, "t_ms") + e.t0_ms
        m = (tt >= t_abs[0]) & (tt <= t_abs[-1])
        c = color_of(e, i)
        ax.plot(arr(t, "x"), arr(t, "y"), color=c, lw=1.4, label=f"{e.ctrl} odometria")
        ax.plot(arr(tr, "x")[m], arr(tr, "y")[m], color=c, lw=1, ls=":", label=f"{e.ctrl} real")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Odometria (estimada) vs pose real (simulador)")
    ax.legend(fontsize=7, ncol=2)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return True


def write_summary(exps, out_dir):
    cols = ["id", "ctrl", "mode", "wheel", "end", "t_s", "path_m", "iae", "ise", "itae",
            "iae_alpha", "eff_v", "eff_pwm", "tv_w", "final_rho", "final_eth_deg",
            "arrive_eth_deg", "safety_events"]
    rows = []
    for e in exps:
        s = dict(e.summary)
        s["id"], s["ctrl"], s["mode"], s["wheel"] = e.id, e.ctrl, e.mode, e.wheel
        rows.append(s)
    csv_p = os.path.join(out_dir, "resumen.csv")
    md_p = os.path.join(out_dir, "resumen.md")
    with open(csv_p, "w") as f:
        f.write(",".join(cols) + "\n")
        for r in rows:
            f.write(",".join(str(r.get(c, "")) for c in cols) + "\n")
    with open(md_p, "w") as f:
        f.write("| " + " | ".join(cols) + " |\n")
        f.write("|" + "---|" * len(cols) + "\n")
        for r in rows:
            vals = []
            for c in cols:
                v = r.get(c, "")
                vals.append(f"{v:.3f}" if isinstance(v, float) else str(v))
            f.write("| " + " | ".join(vals) + " |\n")
    return csv_p, md_p


def main():
    ap = argparse.ArgumentParser(description="Analiza y compara experimentos del robot ROB3D")
    ap.add_argument("logs", nargs="+", help="archivos de registro")
    ap.add_argument("--out", default="analisis", help="carpeta de salida")
    ap.add_argument("--exp", nargs="*", type=int, help="ids de experimentos a incluir")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    for lp in a.logs:
        log = parse_log(lp)
        base = os.path.splitext(os.path.basename(lp))[0]
        exps = [e for e in log.experiments.values() if (not a.exp or e.id in a.exp)]
        print(f"\n=== {lp}: {len(exps)} experimentos ===")
        export_csv(log, os.path.join(a.out, base + "_csv"))

        # verificacion de indices
        for e in exps:
            rc = recompute_metrics(e)
            if rc and e.summary:
                d = abs(rc["iae"] - float(e.summary.get("iae", 0)))
                print(f"  {e.label:32s} fin={e.summary.get('end')}  t={e.summary.get('t_s')} s  "
                      f"IAE={e.summary.get('iae')} (recalculado {rc['iae']:.4f}, dif {d:.4f})")

        groups = {}
        for e in exps:
            groups.setdefault(e.mode, []).append(e)
        for mode, ge in groups.items():
            if mode in ("GOAL", "SQUARE", "PATH", "MANUAL"):
                plot_trajectories(ge, os.path.join(a.out, f"{base}_{mode}_trayectorias.png"),
                                  f"Trayectorias - modo {mode}")
                plot_time_series(ge, os.path.join(a.out, f"{base}_{mode}_series.png"),
                                 f"Evolucion temporal - modo {mode}")
                plot_metrics([e for e in ge if e.summary],
                             os.path.join(a.out, f"{base}_{mode}_indices.png"),
                             f"Indices de desempeno - modo {mode}")
                if plot_odometry_truth(log, ge, os.path.join(a.out, f"{base}_{mode}_odometria.png")):
                    pass
            for e in ge:
                if mode in ("WHEEL", "IDENT") or (mode == "GOAL" and e.wheel == "OPEN"):
                    plot_wheels(e, os.path.join(a.out, f"{base}_exp{e.id}_{mode}_{e.wheel}_orugas.png"))
                if mode == "IDENT":
                    res = analyze_ident(e, os.path.join(a.out, f"{base}_exp{e.id}_ident_ajuste.png"))
                    for side, (off, gain) in res.items():
                        print(f"  IDENT oruga {side}: PWM = {off:.1f} + {gain:.1f}*v  "
                              f"-> sugerencia: SET wh_ff_off {off:.0f} / SET wh_ff_gain {gain:.0f}")
        c, m = write_summary([e for e in exps if e.summary], a.out if len(a.logs) == 1 else
                             os.path.join(a.out, base + "_csv"))
        print("  resumen:", c, m)
    print(f"\nFiguras y tablas en: {os.path.abspath(a.out)}")


if __name__ == "__main__":
    main()
