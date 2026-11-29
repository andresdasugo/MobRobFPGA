#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rover_log_parser.py - Lectura de los registros del robot ROB3D (o del simulador).

El robot envia lineas de texto CSV con un prefijo de tipo ($EXP, $TEL, $SEN, $SUM...).
Este modulo las agrupa por experimento y las convierte en columnas numericas.

Uso como libreria:
    from rover_log_parser import parse_log
    log = parse_log("sesion.txt")
    for exp in log.experiments.values():
        print(exp.id, exp.ctrl, exp.mode, exp.summary.get("iae"))
        x = exp.tel["x"]          # lista de floats (columna x de $TEL)

Uso como programa (exporta CSV por experimento):
    python rover_log_parser.py sesion.txt --csv carpeta_salida
"""
import argparse
import csv
import os
from collections import OrderedDict

# Columnas por defecto (por si el registro no contiene las lineas $HDR)
DEFAULT_COLUMNS = {
    "TEL": "k,t_ms,stage,wp,x,y,th,xg,yg,thg,rho,alpha,eth,v,w,vl_ref,vr_ref,vl,vr,"
           "pwm_l,pwm_r,enc_l1,enc_l2,enc_r1,enc_r2,flags",
    "SEN": "t_ms,us1,us2,us3,us4,us5,us6,us7,us8,us_valid,ax,ay,az,pitch,roll,"
           "adc0,adc1,adc2,adc3,adc4,adc5,adc6,adc7,vbat,i_l,i_r,gps_fix,gps_sats,lat,lon,gps_speed",
    "SUM": "exp,ctrl,mode,wheel,end,t_s,path_m,iae,ise,itae,iae_alpha,eff_v,eff_pwm,tv_w,"
           "final_rho,final_eth_deg,arrive_eth_deg,max_pwm,energy_j,samples,safety_events",
    "STA": "t_ms,state,exp,ctrl,mode,wheel,x,y,th_deg,wp,wp_count,t_exp,last_end,sw,vbat,tx_drop,rx_lines",
    "SIMTRUE": "t_ms,x,y,th",
}
DEFAULT_COLUMNS["DMP"] = DEFAULT_COLUMNS["TEL"]


def _num(s):
    """Convierte a float si se puede; si no, devuelve el texto."""
    try:
        return float(s)
    except ValueError:
        return s


class Table:
    """Tabla de columnas: tabla['x'] -> lista de valores."""

    def __init__(self, columns):
        self.columns = list(columns)
        self.rows = []

    def add(self, values):
        if len(values) < len(self.columns):
            values = values + [float("nan")] * (len(self.columns) - len(values))
        self.rows.append([_num(v) for v in values[:len(self.columns)]])

    def __getitem__(self, col):
        i = self.columns.index(col)
        return [r[i] for r in self.rows]

    def __len__(self):
        return len(self.rows)

    def to_csv(self, path):
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.columns)
            w.writerows(self.rows)


class Experiment:
    def __init__(self, fields, columns):
        # $EXP,id,ctrl,mode,wheel,period_ms,t0_ms,wp_count,version
        self.id = int(float(fields[0]))
        self.ctrl = fields[1] if len(fields) > 1 else "?"
        self.mode = fields[2] if len(fields) > 2 else "?"
        self.wheel = fields[3] if len(fields) > 3 else "?"
        self.period_ms = float(fields[4]) if len(fields) > 4 else 50.0
        self.t0_ms = float(fields[5]) if len(fields) > 5 else 0.0
        self.waypoints = []           # (x, y, th, final)
        self.params = OrderedDict()
        self.events = []
        self.tel = Table(columns["TEL"])
        self.dmp = Table(columns["DMP"])
        self.summary = {}

    @property
    def label(self):
        return f"#{self.id} {self.ctrl}/{self.mode}/{self.wheel}"

    def best_samples(self):
        """Datos del lazo: usa la descarga DUMP (completa) si existe; si no, $TEL."""
        return self.dmp if len(self.dmp) >= len(self.tel) and len(self.dmp) > 0 else self.tel


class RoverLog:
    def __init__(self):
        self.columns = {k: v.split(",") for k, v in DEFAULT_COLUMNS.items()}
        self.experiments = OrderedDict()
        self.sen = Table(self.columns["SEN"])
        self.sta = Table(self.columns["STA"])
        self.truth = Table(self.columns["SIMTRUE"])
        self.events = []
        self.other = []
        self._dump_target = None

    def feed(self, line):
        line = line.replace("\0", "").strip()
        if not line.startswith("$"):
            return
        parts = line[1:].split(",")
        tag, fields = parts[0], parts[1:]
        cur = next(reversed(self.experiments.values())) if self.experiments else None

        if tag == "HDR" and fields:
            kind = fields[0]
            self.columns[kind] = fields[1:]
            if kind == "SEN" and len(self.sen) == 0:
                self.sen = Table(fields[1:])
        elif tag == "EXP":
            exp = Experiment(fields, self.columns)
            self.experiments[exp.id] = exp
        elif tag == "WPT" and cur:
            cur.waypoints.append(tuple(float(v) for v in fields[2:6]))
        elif tag == "PAR" and cur:
            for kv in fields[1:]:
                if "=" in kv:
                    k, v = kv.split("=", 1)
                    cur.params[k] = _num(v)
        elif tag == "TEL" and cur:
            cur.tel.add(fields)
        elif tag == "SUM":
            cols = self.columns.get("SUM", DEFAULT_COLUMNS["SUM"].split(","))
            d = {c: _num(v) for c, v in zip(cols, fields)}
            exp_id = int(d.get("exp", -1))
            if exp_id in self.experiments:
                self.experiments[exp_id].summary = d
        elif tag == "EVT":
            self.events.append(fields)
            if cur:
                cur.events.append(fields)
        elif tag == "SEN":
            self.sen.add(fields)
        elif tag == "STA":
            self.sta.add(fields)
        elif tag == "SIMTRUE":
            self.truth.add(fields)
        elif tag == "DMPBEGIN":
            exp_id = int(float(fields[0]))
            self._dump_target = self.experiments.get(exp_id)
            if self._dump_target:
                self._dump_target.dmp = Table(self.columns["DMP"])
        elif tag == "DMP" and self._dump_target:
            self._dump_target.dmp.add(fields)
        elif tag == "DMPEND":
            self._dump_target = None
        else:
            self.other.append(line)


def parse_lines(lines):
    log = RoverLog()
    for ln in lines:
        log.feed(ln)
    return log


def parse_log(path):
    with open(path, "r", errors="replace") as f:
        # el terminador puede ser \r\n, \n o el heredado \0\r
        data = f.read().replace("\0\r", "\n").replace("\r", "\n")
    return parse_lines(data.split("\n"))


def export_csv(log, outdir, prefix=""):
    os.makedirs(outdir, exist_ok=True)
    files = []
    for exp in log.experiments.values():
        base = f"{prefix}exp{exp.id:03d}_{exp.ctrl}_{exp.mode}_{exp.wheel}"
        t = exp.best_samples()
        if len(t):
            p = os.path.join(outdir, base + "_tel.csv")
            t.to_csv(p)
            files.append(p)
        if exp.params:
            p = os.path.join(outdir, base + "_params.csv")
            with open(p, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["param", "value"])
                w.writerows(exp.params.items())
            files.append(p)
    if len(log.sen):
        p = os.path.join(outdir, prefix + "sensores_sen.csv")
        log.sen.to_csv(p)
        files.append(p)
    sums = [e.summary for e in log.experiments.values() if e.summary]
    if sums:
        p = os.path.join(outdir, prefix + "resumen_sum.csv")
        cols = list(sums[0].keys())
        with open(p, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for s in sums:
                w.writerow(s)
        files.append(p)
    return files


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Convierte un registro del robot en archivos CSV")
    ap.add_argument("log", help="archivo de registro (del robot o del simulador)")
    ap.add_argument("--csv", default="csv", help="carpeta de salida")
    a = ap.parse_args()
    lg = parse_log(a.log)
    for fp in export_csv(lg, a.csv):
        print("escrito", fp)
