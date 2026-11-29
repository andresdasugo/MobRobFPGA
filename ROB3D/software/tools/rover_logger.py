#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
rover_logger.py - Estacion base de PC para el robot ROB3D (registro + consola de comandos).

Conecta con el XBee del PC (adaptador USB-serie), guarda TODO lo que envia el robot en un
archivo de sesion y permite escribir comandos. Al salir exporta CSV por experimento.

Requisitos:  pip install pyserial          (y numpy/matplotlib para analyze_experiments.py)

Uso:
    python rover_logger.py --list                       (muestra los puertos serie)
    python rover_logger.py --port COM5                  (Windows)
    python rover_logger.py --port /dev/ttyUSB0          (Linux)
    python rover_logger.py --port COM5 --script ../sim/escenarios/comparar_goal.txt

Dentro de la consola:
    cualquier texto        -> se envia al robot como comando (ej.  CTRL SMC   START)
    :run archivo.txt       -> ejecuta un guion (mismo formato que los escenarios del simulador;
                              @wait espera la linea $SUM del experimento, @sleep ms espera)
    :csv                   -> exporta ahora los CSV de la sesion
    :v                     -> alterna modo detallado (muestra tambien $TEL y $SEN)
    :q                     -> salir (tambien Ctrl+C)

Las ordenes @place, @sw y @key de los guiones solo tienen sentido en el simulador; aqui se
muestran como recordatorio para el operador y se espera ENTER (coloque el robot y continue).
"""
import argparse
import datetime
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rover_log_parser import parse_log, export_csv   # noqa: E402

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

# Prefijos que se muestran siempre en consola (los de alto volumen solo en modo detallado)
SHOW_ALWAYS = ("$ACK", "$ERR", "$EVT", "$SUM", "$BOOT", "$INF", "$PRM", "$EXP", "$DMPBEGIN",
               "$DMPEND")
SHOW_VERBOSE = ("$TEL", "$SEN", "$STA", "$DMP", "$WPT", "$HDR", "$PAR")


class Station:
    def __init__(self, port, baud, out_dir):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(out_dir, f"sesion_{stamp}.txt")
        self.f = open(self.path, "w", newline="")
        self.out_dir = out_dir
        self.verbose = False
        self.running = True
        self.lines = 0
        self.last_sta = ""
        self.sum_count = 0
        self.lock = threading.Lock()

    # ------------------------------------------------------------------ recepcion
    def reader(self):
        buf = b""
        while self.running:
            try:
                data = self.ser.read(4096)
            except serial.SerialException as exc:
                print(f"\n[ERROR] puerto serie: {exc}")
                self.running = False
                break
            if not data:
                continue
            buf += data
            # el robot termina las lineas en \r\n (o \0\r en el protocolo heredado)
            buf = buf.replace(b"\0\r", b"\n").replace(b"\r", b"\n")
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip()
                if not line:
                    continue
                with self.lock:
                    self.f.write(line + "\n")
                    self.lines += 1
                    if self.lines % 50 == 0:
                        self.f.flush()
                self.show(line)

    def show(self, line):
        if line.startswith("$SUM"):
            self.sum_count += 1
        if line.startswith("$STA"):
            self.last_sta = line
        if line.startswith(SHOW_ALWAYS) or (self.verbose and line.startswith(SHOW_VERBOSE)):
            print("<< " + line)

    # ------------------------------------------------------------------ envio
    def send(self, cmd):
        self.ser.write((cmd.strip() + "\r\n").encode("ascii", errors="ignore"))
        with self.lock:
            self.f.write(f"#PC {cmd.strip()}\n")     # comentario: queda constancia en el registro
        print(">> " + cmd.strip())

    def run_script(self, path):
        print(f"--- ejecutando guion {path}")
        with open(path) as fh:
            for raw in fh:
                ln = raw.strip()
                if not ln or ln.startswith("#"):
                    continue
                if ln.startswith("@wait"):
                    target = self.sum_count + 1
                    t0 = time.time()
                    print("    (esperando el fin del experimento: linea $SUM)")
                    while self.running and self.sum_count < target and time.time() - t0 < 600:
                        time.sleep(0.1)
                elif ln.startswith("@sleep"):
                    time.sleep(float(ln.split()[1]) / 1000.0)
                elif ln.startswith(("@place", "@sw", "@key")):
                    input(f"    OPERADOR: '{ln}' -> prepare el robot y presione ENTER...")
                else:
                    self.send(ln)
                    time.sleep(0.15)       # no saturar el enlace de radio
        print("--- guion terminado")

    def export(self):
        with self.lock:
            if not self.f.closed:
                self.f.flush()
        log = parse_log(self.path)
        csv_dir = os.path.splitext(self.path)[0] + "_csv"
        files = export_csv(log, csv_dir)
        print(f"--- {len(log.experiments)} experimentos, {len(files)} archivos CSV en {csv_dir}")

    def close(self):
        self.running = False
        time.sleep(0.2)
        self.ser.close()
        self.f.close()


def main():
    ap = argparse.ArgumentParser(description="Registro y consola de comandos del robot ROB3D")
    ap.add_argument("--port", help="puerto serie del XBee (COM5, /dev/ttyUSB0...)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default="registros", help="carpeta para las sesiones")
    ap.add_argument("--script", help="guion de comandos a ejecutar al conectar")
    ap.add_argument("--list", action="store_true", help="listar puertos serie")
    a = ap.parse_args()

    if serial is None:
        print("Falta pyserial:  pip install pyserial")
        return 1
    if a.list or not a.port:
        print("Puertos serie disponibles:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device:15s} {p.description}")
        if not a.port:
            print("\nIndique uno con --port")
        return 0

    st = Station(a.port, a.baud, a.out)
    print(f"Conectado a {a.port} @ {a.baud}. Registrando en {st.path}")
    print("Escriba comandos (HELP para la lista del robot, :q para salir)")
    th = threading.Thread(target=st.reader, daemon=True)
    th.start()
    st.send("STATUS")
    try:
        if a.script:
            st.run_script(a.script)
        while st.running:
            cmd = input()
            if cmd.strip() in (":q", ":quit", ":salir"):
                break
            if cmd.startswith(":run"):
                st.run_script(cmd.split(maxsplit=1)[1])
            elif cmd.strip() == ":csv":
                st.export()
            elif cmd.strip() == ":v":
                st.verbose = not st.verbose
                print(f"modo detallado: {st.verbose}")
            elif cmd.strip():
                st.send(cmd)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        st.close()
        st.export()
        print("Sesion cerrada.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
