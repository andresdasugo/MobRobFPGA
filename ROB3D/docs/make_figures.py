#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_figures.py - Genera las figuras del manual (carpeta figuras/).

  1. Diagramas explicativos (hardware, capas, tareas, geometria, lazo, estados).
  2. Ejecuta el simulador y el analisis para obtener las graficas de resultados.

Uso (desde ROB3D/docs):   python make_figures.py
Requiere: gcc + make (para el simulador), numpy y matplotlib.
"""
import math
import os
import shutil
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Polygon, Arc

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figuras")
SW = os.path.join(HERE, "..", "software")
os.makedirs(OUT, exist_ok=True)

INK, INK2 = "#191919", "#666666"
BLUE, ORANGE, AQUA, YELLOW, MAGENTA = "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"
FILL = {"cpu": "#dbe9fa", "sens": "#d6f3ec", "act": "#fde3d6", "com": "#fdf0cc", "neutral": "#f2f2f2"}
plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans"})


def box(ax, x, y, w, h, text, fill="#f2f2f2", edge="#9a9a9a", fs=8.5, bold=False, ink=INK):
    p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.01,rounding_size=0.08",
                       fc=fill, ec=edge, lw=1.0)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=fs, color=ink,
            fontweight="bold" if bold else "normal", wrap=True)
    return (x, y, w, h)


def arrow(ax, p0, p1, color=INK2, both=False, lw=1.2, text=None, toff=(0, 0.08), fs=7.5, rad=0.0):
    a = FancyArrowPatch(p0, p1, arrowstyle="<|-|>" if both else "-|>", mutation_scale=10,
                        color=color, lw=lw, connectionstyle=f"arc3,rad={rad}")
    ax.add_patch(a)
    if text:
        ax.text((p0[0] + p1[0]) / 2 + toff[0], (p0[1] + p1[1]) / 2 + toff[1], text,
                ha="center", va="bottom", fontsize=fs, color=INK2)


def canvas(w, h, xlim, ylim):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.axis("off")
    return fig, ax


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("figura", name)


# --------------------------------------------------------------------------- 1 HARDWARE
def fig_hardware():
    fig, ax = canvas(10, 6.2, (0, 10.6), (0, 6.5))
    ax.add_patch(FancyBboxPatch((2.55, 0.55), 5.5, 5.45, boxstyle="round,pad=0.02,rounding_size=0.12",
                                fc="white", ec=BLUE, lw=1.6))
    ax.text(5.3, 6.15, "FPGA Cyclone IV E (placa DE0-Nano) - sistema Qsys \"System\"",
            ha="center", fontsize=9, fontweight="bold", color=INK)
    rows = [4.95, 3.75, 2.55, 1.35]           # centros verticales de las 4 filas
    h = 0.9
    left_int = ["IP QUADRATURE_\nENCODER (x4)", "8 UART DIST1..8\n9600 baud", "Core SPI\nacelerometro",
                "Core ADC\n8 canales"]
    left_ext = ["4 encoders de\ncuadratura\n(2 por oruga)", "8 sensores\nultrasonido\nMaxBotix",
                "Acelerometro\nADXL345 (placa)", "ADC128S022 (placa)\nbateria, corrientes"]
    right_int = ["UART GPS\n9600 baud", "PIO MOTORES\n+ PWM1 / PWM2", "PIO LED[7:0]", "UART XBEE\n115200 baud"]
    right_ext = ["Receptor GPS\n(pin sin asignar\nen ROB3D.v)", "Puente H +\n4 motores\n(PWM 25 kHz)",
                 "8 LEDs\nde la placa", "XBee <-> XBee\n+ PC (registro)"]
    lfill = [FILL["sens"]] * 4
    rfill = [FILL["sens"], FILL["act"], FILL["act"], FILL["com"]]
    for i, y in enumerate(rows):
        box(ax, 0.1, y - h / 2, 1.95, h, left_ext[i], lfill[i], fs=7.5)
        box(ax, 2.8, y - h / 2, 1.55, h, left_int[i], lfill[i], fs=7.5)
        arrow(ax, (2.05, y), (2.8, y))
        box(ax, 6.25, y - h / 2, 1.55, h, right_int[i], rfill[i], fs=7.5)
        box(ax, 8.55, y - h / 2, 1.95, h, right_ext[i], rfill[i], fs=7.5)
        if i == 0:
            arrow(ax, (8.55, y), (7.8, y))              # GPS -> FPGA (entrada)
        elif i == 3:
            arrow(ax, (7.8, y), (8.55, y), both=True)   # radio bidireccional
        else:
            arrow(ax, (7.8, y), (8.55, y))              # salidas
    box(ax, 4.6, 3.3, 1.4, 2.1, "Nios II/f\n100 MHz\n\nFreeRTOS\n\nSDRAM 32 MB\nflash EPCS",
        FILL["cpu"], BLUE, fs=8, bold=True)
    box(ax, 4.6, 0.95, 1.4, 0.95, "PIO SW[3:0]\nPIO KEY[1:0]", FILL["sens"], fs=7.5)
    ax.text(5.3, 2.55, "bus\nAvalon-MM", ha="center", va="center", fontsize=7.5, color=INK2, style="italic")
    for y in rows:
        ax.plot([4.35, 4.6], [y, y], color=INK2, lw=0.8) if y >= 3.3 else None
    ax.text(5.3, 0.2, "Verde = sensores (entradas)    Naranja = actuadores (salidas)    Amarillo = comunicacion",
            ha="center", fontsize=7.5, color=INK2)
    save(fig, "fig_hardware.png")


# ----------------------------------------------------------------------------- 2 CAPAS
def fig_capas():
    fig, ax = canvas(9.5, 5.6, (0, 10), (0, 6.2))
    layers = [
        (5.1, "APLICACION (portable):  rover_pose_controller (5 controladores)  |  rover_wheel_control  |  rover_mission\n"
              "rover_odometry  |  rover_pid  |  rover_metrics  |  rover_logger  |  rover_commands  |  rover_params", FILL["cpu"]),
        (4.05, "NUCLEO (portable):  rover_control.c (lazo y experimentos)   +   rover_supervisor.c (usuario, LEDs, telemetria)", FILL["cpu"]),
        (3.0, "INTERFACES:  rover_hw.h   rover_sensing.h   rover_comm.h   rover_port.h", FILL["neutral"]),
    ]
    for y, t, f in layers:
        box(ax, 0.3, y, 9.4, 0.85, t, f, fs=8)
    box(ax, 0.3, 1.55, 4.55, 1.2, "FIRMWARE (Nios II)\nrover_hw.c  rover_sensing.c  rover_comm.c\nrover_port_freertos.c  rover_tasks.c  ROB3D_FreeRTOS.c",
        FILL["act"], fs=7.8)
    box(ax, 5.15, 1.55, 4.55, 1.2, "SIMULADOR (PC, carpeta sim/)\nsim_hw.c (modelo fisico)  sim_sensing.c\nsim_comm.c  sim_port.c  sim_main.c",
        FILL["sens"], fs=7.8)
    box(ax, 0.3, 0.35, 4.55, 0.95, "FreeRTOS 10.3 + HAL de Altera (BSP)\nFPGA DE0-Nano", FILL["neutral"], fs=7.8)
    box(ax, 5.15, 0.35, 4.55, 0.95, "gcc + modelo del robot\n(rover_sim, unit_tests)", FILL["neutral"], fs=7.8)
    ax.text(5.0, 6.05, "Capas del software: el MISMO codigo de control corre en el robot y en el simulador",
            ha="center", fontsize=9, fontweight="bold", color=INK)
    save(fig, "fig_capas.png")


# ---------------------------------------------------------------------------- 3 TAREAS
def fig_tareas():
    fig, ax = canvas(10, 6.0, (0, 10.4), (0, 6.3))
    box(ax, 0.1, 4.6, 2.1, 1.1, "ISR UART x9\n(ultrasonido, GPS)\nISR KEY", FILL["neutral"], fs=7.8)
    box(ax, 2.7, 4.6, 2.2, 1.1, "buffers\ncirculares\n128 B c/u", FILL["neutral"], fs=7.8)
    box(ax, 5.4, 4.6, 2.3, 1.1, "T_sens  (media)\n10 ms\nparsers, ADXL345, ADC", FILL["sens"], fs=7.8, bold=True)
    box(ax, 8.2, 4.6, 2.1, 1.1, "foto de\nsensores\n(rover_sensors_t)", FILL["neutral"], fs=7.8)
    box(ax, 5.4, 2.55, 2.3, 1.3, "T_ctrl  (ALTA)\n50 ms\nodometria, control,\nmotores, registro", FILL["cpu"], fs=7.8, bold=True)
    box(ax, 8.2, 2.7, 2.1, 1.0, "encoders\nmotores (PWM)", FILL["act"], fs=7.8)
    box(ax, 2.7, 2.55, 2.2, 1.3, "T_supv  (baja)\n20 ms\ncomandos, KEY, SW,\nLEDs, \\$SEN, \\$STA", FILL["com"], fs=7.8, bold=True)
    box(ax, 0.1, 2.7, 2.1, 1.0, "LEDs, SW,\npulsadores", FILL["act"], fs=7.8)
    box(ax, 2.7, 0.4, 2.2, 1.2, "cola RX\n8 lineas", FILL["neutral"], fs=7.8)
    box(ax, 5.4, 0.4, 2.3, 1.2, "cola TX\n48 lineas", FILL["neutral"], fs=7.8)
    box(ax, 8.2, 0.4, 2.1, 1.2, "T_comm (baja) 2 ms\nUART XBEE\n<-> PC", FILL["com"], fs=7.8, bold=True)
    arrow(ax, (2.2, 5.15), (2.7, 5.15))
    arrow(ax, (4.9, 5.15), (5.4, 5.15))
    arrow(ax, (7.7, 5.15), (8.2, 5.15))
    arrow(ax, (9.25, 4.6), (7.7, 3.5), text="copia", toff=(0.3, 0.0))
    arrow(ax, (7.7, 3.2), (8.2, 3.2), both=True)
    arrow(ax, (5.4, 3.2), (4.9, 3.2), both=True)
    arrow(ax, (2.7, 3.2), (2.2, 3.2), both=True)
    arrow(ax, (6.55, 2.55), (6.55, 1.6), text="\\$TEL \\$EVT \\$SUM", toff=(0.75, -0.1), fs=6.8)
    arrow(ax, (3.8, 2.55), (5.6, 1.6), text="", rad=0.0)
    arrow(ax, (7.7, 1.0), (8.2, 1.0))
    arrow(ax, (8.2, 0.7), (4.9, 0.7), rad=0.0)
    arrow(ax, (3.8, 1.6), (3.8, 2.55), text="comandos", toff=(-0.45, -0.1), fs=6.8)
    ax.text(5.2, 6.05, "Tareas de FreeRTOS, interrupciones y flujo de datos", ha="center",
            fontsize=9, fontweight="bold", color=INK)
    save(fig, "fig_tareas.png")


# ------------------------------------------------------------------------- 4 GEOMETRIA
def fig_geometria():
    fig, ax = plt.subplots(figsize=(6.4, 5.0))
    rx, ry, th = 0.35, 0.35, math.radians(15)
    gx, gy, gth = 1.6, 1.25, math.radians(80)
    phi = math.atan2(gy - ry, gx - rx)
    # ejes
    ax.annotate("", xy=(2.05, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color=INK2))
    ax.annotate("", xy=(0, 1.75), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color=INK2))
    ax.text(2.07, -0.02, "x", color=INK2)
    ax.text(-0.06, 1.77, "y", color=INK2)
    # robot (triangulo)
    L = 0.2
    pts = [(rx + L * math.cos(th), ry + L * math.sin(th)),
           (rx + 0.6 * L * math.cos(th + 2.5), ry + 0.6 * L * math.sin(th + 2.5)),
           (rx + 0.6 * L * math.cos(th - 2.5), ry + 0.6 * L * math.sin(th - 2.5))]
    ax.add_patch(Polygon(pts, closed=True, fc=FILL["cpu"], ec=BLUE, lw=1.5))
    ax.annotate("", xy=(rx + 0.55 * math.cos(th), ry + 0.55 * math.sin(th)), xytext=(rx, ry),
                arrowprops=dict(arrowstyle="-|>", color=BLUE, lw=1.5))
    ax.plot([rx, rx + 0.5], [ry, ry], ls=":", color=INK2, lw=1)
    ax.add_patch(Arc((rx, ry), 0.6, 0.6, theta1=0, theta2=math.degrees(th), color=BLUE))
    ax.text(rx + 0.33, ry + 0.025, r"$\theta$", color=BLUE, fontsize=11)
    # objetivo
    ax.plot(gx, gy, marker="*", ms=14, color=ORANGE)
    ax.annotate("", xy=(gx + 0.4 * math.cos(gth), gy + 0.4 * math.sin(gth)), xytext=(gx, gy),
                arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.5))
    ax.text(gx + 0.06, gy - 0.12, r"objetivo $(x_g, y_g, \theta_g)$", color=INK, fontsize=8.5)
    # rho
    ax.plot([rx, gx], [ry, gy], color=INK, lw=1.4)
    ax.text((rx + gx) / 2 - 0.12, (ry + gy) / 2 + 0.06, r"$\rho$", fontsize=12, color=INK)
    # alpha: entre theta y phi en el robot
    ax.add_patch(Arc((rx, ry), 0.95, 0.95, theta1=math.degrees(th), theta2=math.degrees(phi), color=AQUA, lw=1.6))
    am = (th + phi) / 2
    ax.text(rx + 0.52 * math.cos(am) + 0.02, ry + 0.52 * math.sin(am), r"$\alpha$", color="#00876b", fontsize=12)
    # beta en el objetivo: entre la prolongacion de la linea (phi) y theta_g
    ax.plot([gx, gx + 0.35 * math.cos(phi)], [gy, gy + 0.35 * math.sin(phi)], ls=":", color=INK2)
    ax.add_patch(Arc((gx, gy), 0.5, 0.5, theta1=math.degrees(phi), theta2=math.degrees(gth), color=MAGENTA, lw=1.6))
    bm = (phi + gth) / 2
    ax.text(gx + 0.3 * math.cos(bm) + 0.02, gy + 0.3 * math.sin(bm), r"$\beta$", color="#c2185b", fontsize=12)
    ax.text(rx - 0.05, ry - 0.17, r"robot $(x, y, \theta)$", fontsize=8.5, color=INK)
    ax.set_xlim(-0.1, 2.3)
    ax.set_ylim(-0.25, 1.85)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(r"Errores usados por los controladores:  $\rho$ distancia,  $\alpha=\phi-\theta$,  $\beta=\theta_g-\phi$",
                 fontsize=9)
    save(fig, "fig_geometria.png")


# ------------------------------------------------------------------------------ 5 LAZO
def fig_lazo():
    fig, ax = canvas(10.5, 3.7, (0, 11.6), (0, 3.9))
    blocks = [
        (0.1, "objetivo /\nmision", FILL["neutral"]),
        (1.55, "controlador\nde pose\n(1 de 5)", FILL["cpu"]),
        (3.0, "limites v,w\n+ aceleracion", FILL["neutral"]),
        (4.45, "seguridad\n(ultrasonido)", FILL["sens"]),
        (5.9, "cinematica\ninversa", FILL["neutral"]),
        (7.35, "control de\norugas\n(OPEN / PI)", FILL["cpu"]),
        (8.8, "puente H\n+ motores", FILL["act"]),
        (10.25, "robot\n(orugas)", FILL["act"]),
    ]
    for x, t, f in blocks:
        box(ax, x, 2.0, 1.25, 1.1, t, f, fs=7.6)
    labels = ["pose\nobjetivo", "v, w", "v, w", "v, w", "vL*, vR*", "PWM\n+-255", "par"]
    for i in range(len(blocks) - 1):
        x0 = blocks[i][0] + 1.25
        x1 = blocks[i + 1][0]
        arrow(ax, (x0, 2.55), (x1, 2.55))
        ax.text((x0 + x1) / 2, 3.15, labels[i], ha="center", fontsize=6.8, color=INK2)
    box(ax, 8.8, 0.25, 1.25, 1.0, "encoders\n(IP x4)", FILL["sens"], fs=7.6)
    box(ax, 4.45, 0.25, 2.7, 1.0, "odometria: pose (x, y, theta)\ny velocidad de orugas vL, vR", FILL["neutral"], fs=7.6)
    arrow(ax, (10.85, 2.0), (10.05, 0.75))
    arrow(ax, (8.8, 0.75), (7.15, 0.75))
    arrow(ax, (4.45, 0.75), (2.2, 2.0), text="pose", toff=(-0.4, -0.1))
    arrow(ax, (7.15, 0.95), (7.95, 2.0), text="vL, vR medidas", toff=(0.9, -0.2))
    ax.text(5.8, 3.75, "Lazo de control ejecutado cada 50 ms por la tarea T_ctrl", ha="center",
            fontsize=9, fontweight="bold", color=INK)
    save(fig, "fig_lazo.png")


# --------------------------------------------------------------------------- 6 ESTADOS
def fig_estados():
    fig, ax = canvas(8.5, 3.4, (0, 9), (0, 3.6))
    box(ax, 0.4, 1.2, 2.2, 1.2, "IDLE\nmotores apagados\n(prueba MOTOR posible)", FILL["neutral"], fs=8, bold=False)
    box(ax, 6.4, 1.2, 2.2, 1.2, "RUNNING\ncontrol activo\nregistro $TEL", FILL["cpu"], fs=8)
    arrow(ax, (2.6, 2.2), (6.4, 2.2), text="START (comando) o KEY0", toff=(0, 0.05), fs=7.5, rad=-0.15)
    arrow(ax, (6.4, 1.4), (2.6, 1.4), text="", rad=-0.15)
    ax.text(4.5, 0.45, "llego (REACHED) / tiempo agotado (TIMEOUT) /\nSTOP, KEY0, KEY1 (ABORTED)  ->  se envia \\$SUM",
            ha="center", fontsize=7.5, color=INK2)
    ax.text(4.5, 3.35, "Maquina de estados de un experimento", ha="center", fontsize=9, fontweight="bold", color=INK)
    save(fig, "fig_estados.png")


# ------------------------------------------------------------------- 7 RESULTADOS SIM
def resultados():
    sim = os.path.join(SW, "sim")
    tools = os.path.join(SW, "tools")
    subprocess.run(["make", "-s", "-C", sim, "rover_sim"], check=True)
    subprocess.run(["make", "-s", "-C", sim, "run"], check=True)
    tmp = os.path.join(HERE, "_analisis_tmp")
    logs = [os.path.join(sim, "resultados", n) for n in
            ("comparar_goal.txt", "comparar_square.txt", "pruebas_ruedas.txt")]
    subprocess.run([sys.executable, os.path.join(tools, "analyze_experiments.py")] + logs +
                   ["--out", tmp], check=True)
    mapping = {
        "comparar_goal_GOAL_trayectorias.png": "res_goal_trayectorias.png",
        "comparar_goal_GOAL_series.png": "res_goal_series.png",
        "comparar_goal_GOAL_indices.png": "res_goal_indices.png",
        "comparar_goal_GOAL_odometria.png": "res_goal_odometria.png",
        "comparar_square_SQUARE_trayectorias.png": "res_square_trayectorias.png",
        "comparar_square_SQUARE_indices.png": "res_square_indices.png",
        "pruebas_ruedas_exp1_ident_ajuste.png": "res_ident_ajuste.png",
        "pruebas_ruedas_exp1_IDENT_PI_orugas.png": "res_ident_orugas.png",
        "pruebas_ruedas_exp2_WHEEL_OPEN_orugas.png": "res_wheel_open.png",
        "pruebas_ruedas_exp3_WHEEL_PI_orugas.png": "res_wheel_pi.png",
    }
    for src, dst in mapping.items():
        shutil.copy(os.path.join(tmp, src), os.path.join(OUT, dst))
        print("figura", dst)
    for sub in ("comparar_goal_csv", "comparar_square_csv", "pruebas_ruedas_csv"):
        shutil.copy(os.path.join(tmp, sub, "resumen.csv"), os.path.join(OUT, sub.replace("_csv", "_resumen.csv")))
    shutil.rmtree(tmp)


def tabla_parametros():
    """Extrae la tabla de parametros (nombre, defecto, rango, ayuda) del codigo fuente."""
    import json
    import re
    sys.path.insert(0, os.path.join(SW, "tools"))
    from rover_log_parser import parse_log
    src = open(os.path.join(SW, "ROB3D", "rover_params.c")).read()
    cfg = open(os.path.join(SW, "ROB3D", "rover_config.h")).read()
    rows = re.findall(r'\{\s*"(\w+)",\s*P\((\w+)\),\s*([-\d.f]+),\s*([-\d.f]+),\s*"([^"]*)"\s*\}', src)
    log = parse_log(os.path.join(SW, "sim", "resultados", "comparar_goal.txt"))
    defaults = dict(next(iter(log.experiments.values())).params)
    defaults["tel_div"] = float(re.search(r"DEFAULT_TEL_DIV\s+(\d+)", cfg).group(1))
    defaults["sen_div"] = float(re.search(r"DEFAULT_SEN_DIV\s+(\d+)", cfg).group(1))
    out = [{"name": n, "default": defaults.get(n), "min": float(a.rstrip("f")), "max": float(b.rstrip("f")),
            "help": h} for n, _f, a, b, h in rows]
    with open(os.path.join(OUT, "parametros.json"), "w") as fh:
        json.dump(out, fh, indent=1, ensure_ascii=False)
    print("tabla de parametros:", len(out))


if __name__ == "__main__":
    fig_hardware()
    fig_capas()
    fig_tareas()
    fig_geometria()
    fig_lazo()
    fig_estados()
    resultados()
    tabla_parametros()
