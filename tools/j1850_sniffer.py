#!/usr/bin/env python3
"""
j1850_sniffer.py - Captura y analisis del bus J1850 PWM (Ford SCP) con un ELM327.

Uso:
  python3 j1850_sniffer.py log --port /dev/ttyUSB0 --out captura.csv
      Escucha el bus (ATMA) y guarda cada trama con marca de tiempo.
      Mientras graba, escribe una etiqueta y pulsa Enter (p. ej. "acelero")
      para insertar un marcador en el CSV. Ctrl-C para terminar.

  python3 j1850_sniffer.py analyze captura.csv
      Resume por cabecera: numero de tramas, periodo medio, jitter
      y que bytes cambian (con sus valores) a lo largo de la captura.

  python3 j1850_sniffer.py analyze captura.csv --between "acelero" "suelto"
      Igual, pero solo con las tramas entre dos marcadores.

Requisitos: pip install pyserial
"""

import argparse
import csv
import statistics
import sys
import threading
import time
from collections import defaultdict

# ---------------------------------------------------------------- CRC J1850

def crc_j1850(data: bytes) -> int:
    """CRC-8 SAE J1850: polinomio 0x1D, valor inicial 0xFF, XOR final 0xFF."""
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def parse_frame(line: str):
    """'A1291002 0000C2' o 'A1 29 10 ...' -> lista de bytes, o None si no es trama."""
    hexstr = line.replace(" ", "")
    if len(hexstr) < 8 or len(hexstr) % 2 or any(c not in "0123456789ABCDEFabcdef" for c in hexstr):
        return None
    return [int(hexstr[i:i + 2], 16) for i in range(0, len(hexstr), 2)]

# ---------------------------------------------------------------- Captura

def elm_cmd(ser, cmd: str, timeout: float = 3.0) -> str:
    """Envia un comando AT/OBD y devuelve la respuesta hasta el prompt '>'."""
    ser.reset_input_buffer()
    ser.write((cmd + "\r").encode())
    ser.timeout = timeout
    return ser.read_until(b">").decode(errors="replace").replace(">", "").strip()


def log(args):
    import serial  # importado aqui para que 'analyze' funcione sin pyserial

    ser = serial.Serial(args.port, args.baud, timeout=3)
    time.sleep(0.5)

    print("Inicializando ELM327...")
    for c in ["ATZ", "ATE0", "ATL0", "ATS0", "ATH1", "ATSP1"]:
        r = elm_cmd(ser, c, timeout=5)
        print(f"  {c:6s} -> {r.splitlines()[-1] if r else '(sin respuesta)'}")
    print("  ATRV   ->", elm_cmd(ser, "ATRV"))

    # Hilo para leer marcadores del teclado sin bloquear la captura
    markers = []
    lock = threading.Lock()
    stop = threading.Event()

    def read_keyboard():
        while not stop.is_set():
            label = sys.stdin.readline().strip()
            if label:
                with lock:
                    markers.append(label)

    threading.Thread(target=read_keyboard, daemon=True).start()

    f = open(args.out, "w", newline="")
    w = csv.writer(f)
    w.writerow(["t_s", "tipo", "cabecera", "datos", "crc_ok", "raw"])

    t0 = time.monotonic()
    n_frames = n_bad = n_overflow = 0
    buf = b""

    def start_monitor():
        ser.write(b"ATMA\r")

    print(f"\nGrabando en {args.out}. Escribe una etiqueta + Enter para marcar. Ctrl-C para parar.\n")
    start_monitor()
    ser.timeout = 0.05

    try:
        while True:
            with lock:
                while markers:
                    m = markers.pop(0)
                    t = time.monotonic() - t0
                    w.writerow([f"{t:.4f}", "MARCA", "", m, "", ""])
                    print(f"[{t:8.3f}] ---- MARCA: {m}")

            buf += ser.read(256)
            while b"\r" in buf:
                raw, buf = buf.split(b"\r", 1)
                line = raw.decode(errors="replace").strip().replace(">", "")
                if not line:
                    continue
                t = time.monotonic() - t0

                if "BUFFER FULL" in line or "STOPPED" in line:
                    n_overflow += 1
                    w.writerow([f"{t:.4f}", "AVISO", "", line, "", line])
                    print(f"[{t:8.3f}] !! {line} -> reiniciando ATMA")
                    start_monitor()
                    continue

                frame = parse_frame(line)
                if frame is None:
                    w.writerow([f"{t:.4f}", "OTRO", "", line, "", line])
                    continue

                header = " ".join(f"{b:02X}" for b in frame[:3])
                data = " ".join(f"{b:02X}" for b in frame[3:-1])
                ok = crc_j1850(bytes(frame[:-1])) == frame[-1]
                n_frames += 1
                n_bad += not ok
                w.writerow([f"{t:.4f}", "TRAMA", header, data, int(ok), line])

                if not args.quiet:
                    print(f"[{t:8.3f}] {header} | {data}{'' if ok else '  <-- CRC MAL'}")

            # El ELM sale de ATMA si recibe cualquier caracter, y entonces
            # devuelve el prompt. Si lo vemos sin haber parado nosotros, reanudamos.
            if buf.endswith(b">"):
                buf = b""
                start_monitor()

    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        ser.write(b"\r")  # cualquier caracter detiene ATMA
        time.sleep(0.2)
        ser.close()
        f.close()
        dur = time.monotonic() - t0
        print(f"\nFin. {n_frames} tramas en {dur:.1f} s "
              f"({n_frames / dur if dur else 0:.1f} tramas/s), "
              f"{n_bad} con CRC incorrecto, {n_overflow} desbordamientos del ELM.")

# ---------------------------------------------------------------- Validacion

def validate(args):
    """Alterna peticiones OBD y escucha del bus en ciclos cortos para comparar
    cada senal del broadcast con su PID estandar casi en el mismo instante."""
    import serial

    ser = serial.Serial(args.port, args.baud, timeout=3)
    time.sleep(0.5)
    for c in ["ATZ", "ATE0", "ATL0", "ATS0", "ATH1", "ATSP1"]:
        elm_cmd(ser, c, timeout=5)

    def obd(pid):
        """Devuelve los bytes de datos de la respuesta al PID (modo 01) o None."""
        for line in elm_cmd(ser, f"01{pid:02X}").splitlines():
            f = parse_frame(line.strip())
            if f and len(f) > 5 and f[3] == 0x41 and f[4] == pid:
                return f[5:-1]
        return None

    def listen(secs):
        """ATMA durante 'secs' segundos; devuelve la lista de tramas validas."""
        ser.reset_input_buffer()
        ser.write(b"ATMA\r")
        end = time.monotonic() + secs
        buf = b""
        ser.timeout = 0.05
        while time.monotonic() < end:
            buf += ser.read(256)
        ser.write(b"\r")                       # detiene ATMA
        ser.timeout = 2
        buf += ser.read_until(b">")
        frames = []
        for raw in buf.split(b"\r"):
            f = parse_frame(raw.decode(errors="replace").strip().replace(">", ""))
            if f and crc_j1850(bytes(f[:-1])) == f[-1]:
                frames.append(f)
        return frames

    out = csv.writer(open(args.out, "w", newline=""))
    out.writerow(["t_s", "rpm_obd", "rpm_bus", "temp_obd", "temp_bus",
                  "tps_obd_raw", "tps_obd_pct", "b5_bus"])
    print(f"{'t':>6s} | {'RPM obd':>8s} {'RPM bus':>8s} | {'T obd':>6s} {'T bus':>6s} | "
          f"{'TPS obd':>12s} {'b5 bus':>6s}")
    print("-" * 70)

    t0 = time.monotonic()
    try:
        for _ in range(args.cycles):
            t = time.monotonic() - t0
            r = obd(0x0C)
            rpm_obd = (r[0] * 256 + r[1]) / 4 if r and len(r) >= 2 else None
            r = obd(0x05)
            temp_obd = r[0] - 40 if r else None
            r = obd(0x11)
            tps_raw = r[0] if r else None

            frames = listen(args.window)
            f1b = [f for f in frames if f[:3] == [0x81, 0x1B, 0x10] and len(f) >= 10]
            f49 = [f for f in frames if f[:3] == [0x81, 0x49, 0x10] and len(f) >= 6]
            rpm_bus = statistics.mean((f[4] * 256 + f[5]) / 4 for f in f1b) if f1b else None
            b5_bus = statistics.mean(f[8] for f in f1b) if f1b else None
            temp_bus = f49[-1][4] - 40 if f49 else None

            def s(x, fmt):
                return format(x, fmt) if x is not None else "-"

            tps_pct = tps_raw * 100 / 255 if tps_raw is not None else None
            print(f"{t:6.1f} | {s(rpm_obd, '8.0f')} {s(rpm_bus, '8.0f')} | "
                  f"{s(temp_obd, '6.0f')} {s(temp_bus, '6.0f')} | "
                  f"{s(tps_raw, '3d'):>3s} ({s(tps_pct, '4.1f')}%) {s(b5_bus, '6.1f')}")
            out.writerow([f"{t:.2f}", rpm_obd, rpm_bus, temp_obd, temp_bus,
                          tps_raw, tps_pct, b5_bus])
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"\r")
        ser.close()
        print(f"\nGuardado en {args.out}. 'T bus' puede salir '-' si la trama de 1 Hz"
              f" no cayo en la ventana; sube --window si pasa a menudo.")

# ---------------------------------------------------------------- Analisis

def analyze(args):
    rows = list(csv.DictReader(open(args.csv)))

    if args.between:
        a, b = args.between
        idx = {r["datos"]: i for i, r in enumerate(rows) if r["tipo"] == "MARCA"}
        if a not in idx or b not in idx:
            sys.exit(f"No encuentro los marcadores. Disponibles: {list(idx)}")
        rows = rows[idx[a]:idx[b] + 1]

    by_header = defaultdict(list)
    for r in rows:
        if r["tipo"] == "TRAMA" and r["crc_ok"] == "1":
            by_header[r["cabecera"]].append((float(r["t_s"]), r["datos"].split()))

    print(f"{'cabecera':10s} {'n':>5s} {'periodo':>9s} {'jitter':>8s}  bytes que cambian")
    print("-" * 78)
    for header in sorted(by_header):
        msgs = by_header[header]
        times = [t for t, _ in msgs]
        deltas = [b - a for a, b in zip(times, times[1:])]
        per = f"{statistics.mean(deltas) * 1000:7.0f}ms" if deltas else "      -"
        jit = f"{statistics.pstdev(deltas) * 1000:6.0f}ms" if len(deltas) > 1 else "     -"

        # Para cada posicion de byte, que valores distintos aparecen
        maxlen = max(len(d) for _, d in msgs)
        changes = []
        for i in range(maxlen):
            vals = sorted({d[i] for _, d in msgs if i < len(d)})
            if len(vals) > 1:
                shown = ",".join(vals[:6]) + ("..." if len(vals) > 6 else "")
                changes.append(f"b{i}[{len(vals)}]:{shown}")

        print(f"{header:10s} {len(msgs):5d} {per:>9s} {jit:>8s}  "
              f"{' '.join(changes) if changes else '(constante: ' + ' '.join(msgs[0][1]) + ')'}")

    marks = [r for r in rows if r["tipo"] == "MARCA"]
    if marks:
        print("\nMarcadores:", ", ".join(f"{m['datos']}@{float(m['t_s']):.1f}s" for m in marks))
    print("\nNota: los tiempos son de llegada al PC (incluyen buffer del ELM y latencia USB),"
          " no del bus real.")

# ---------------------------------------------------------------- Grafica

def plot(args):
    import matplotlib.pyplot as plt

    rows = list(csv.DictReader(open(args.csv)))
    header = args.header.upper()
    i0, i1 = (int(x) for x in args.bytes.split("-")) if "-" in args.bytes else (int(args.bytes),) * 2

    t, v = [], []
    for r in rows:
        if r["tipo"] == "TRAMA" and r["crc_ok"] == "1" and r["cabecera"] == header:
            d = r["datos"].split()
            if len(d) > i1:
                raw = int("".join(d[i0:i1 + 1]), 16)  # big-endian: b1b2 -> b1*256 + b2
                nbits = 8 * (i1 - i0 + 1)
                if args.signed and raw >= 1 << (nbits - 1):
                    raw -= 1 << nbits                  # complemento a dos
                t.append(float(r["t_s"]))
                v.append(raw * args.scale + args.offset)

    if not t:
        sys.exit(f"No hay tramas validas con cabecera '{header}' y bytes {args.bytes}.")

    fig, ax = plt.subplots(figsize=(11, 4))
    ax.plot(t, v, ".-", markersize=3, linewidth=1)
    for r in rows:
        if r["tipo"] == "MARCA":
            ax.axvline(float(r["t_s"]), color="red", linestyle="--", linewidth=1)
            ax.text(float(r["t_s"]), ax.get_ylim()[1], r["datos"], color="red",
                    rotation=90, va="top", ha="right", fontsize=8)
    ax.set_xlabel("tiempo (s)")
    ax.set_ylabel(f"b{args.bytes} x {args.scale} + {args.offset}")
    ax.set_title(f"{header}  bytes {args.bytes}   (min {min(v):.1f}, max {max(v):.1f})")
    ax.grid(alpha=0.3)
    fig.tight_layout()

    if args.save:
        fig.savefig(args.save, dpi=120)
        print("Guardada en", args.save)
    else:
        plt.show()

# ---------------------------------------------------------------- CLI

def main():
    p = argparse.ArgumentParser(description="Sniffer J1850 PWM con ELM327")
    sub = p.add_subparsers(dest="cmd", required=True)

    pl = sub.add_parser("log", help="capturar el bus")
    pl.add_argument("--port", default="/dev/ttyUSB0")
    pl.add_argument("--baud", type=int, default=38400)
    pl.add_argument("--out", default=time.strftime("captura_%Y%m%d_%H%M%S.csv"))
    pl.add_argument("--quiet", action="store_true", help="no imprimir cada trama")
    pl.set_defaults(func=log)

    pa = sub.add_parser("analyze", help="analizar una captura")
    pa.add_argument("csv")
    pa.add_argument("--between", nargs=2, metavar=("MARCA_INICIO", "MARCA_FIN"))
    pa.set_defaults(func=analyze)

    pv = sub.add_parser("validate", help="comparar senales del bus con PIDs OBD")
    pv.add_argument("--port", default="/dev/ttyUSB0")
    pv.add_argument("--baud", type=int, default=38400)
    pv.add_argument("--cycles", type=int, default=20)
    pv.add_argument("--window", type=float, default=1.5, help="segundos de escucha por ciclo")
    pv.add_argument("--out", default=time.strftime("validacion_%Y%m%d_%H%M%S.csv"))
    pv.set_defaults(func=validate)

    pp = sub.add_parser("plot", help="dibujar una senal a lo largo del tiempo")
    pp.add_argument("csv")
    pp.add_argument("header", help='cabecera entre comillas, p. ej. "81 1B 10"')
    pp.add_argument("bytes", help='un byte ("5") o un rango big-endian ("1-2")')
    pp.add_argument("--scale", type=float, default=1.0)
    pp.add_argument("--offset", type=float, default=0.0)
    pp.add_argument("--signed", action="store_true", help="interpretar como entero con signo")
    pp.add_argument("--save", help="guardar como PNG en vez de mostrar")
    pp.set_defaults(func=plot)

    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()