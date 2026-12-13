#!/usr/bin/env python3
"""EMAC IMU 1.6 - Servidor receptor de tramas por Wi-Fi.

Escucha las tramas que manda el sensor (libs/wifi_link.py del firmware) por
UDP y/o TCP y las guarda en archivos mensuales: una carpeta por equipo y,
dentro, la subcarpeta "datos":

    <DATA_DIR>/<ID del equipo>/datos/<FILE_PREFIX><AAAA-MM>.txt   (p. ej. IMU_2026-12.txt)

Cada línea guardada:   <fecha y hora de recepción> TAB <trama>    p. ej.
    2026-12-12T21:30:05Z	$WSPC	...

Configuración: server_config.py (en esta misma carpeta) o el archivo indicado
con --config. Solo usa la biblioteca estándar de Python 3 (3.6 o más nuevo).

Uso:
    python3 emac_server.py                 # con server_config.py
    python3 emac_server.py --config otro.py
    python3 emac_server.py --port 6000 --data /ruta/equipos   # sobrescribe
"""
import argparse
import datetime
import os
import re
import signal
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))

DEFAULTS = {
    "LISTEN_HOST": "0.0.0.0",
    "LISTEN_PORT": 5005,
    "PROTOCOL": "BOTH",
    "TCP_IDLE_TIMEOUT_S": 1800,
    "DATA_DIR": "equipos",
    "DATA_SUBDIR": "datos",
    "FILE_PERIOD": "MONTH",
    "FILE_PREFIX": "IMU_",
    "SPLIT_BY_FRAME": False,
    "SAVE_FRAMES": ["$HT", "$WSTS", "$WDIR", "$WSPC"],
    "TIMESTAMP_UTC": True,
    "SAVE_SENDER_IP": False,
    "NO_ID_NAME": "SIN_ID",
    "LOG_FILE": "emac_server.log",
    "SUMMARY_EVERY_MIN": 60,
    "ECHO": False,
}

SAFE = re.compile(r"[^A-Za-z0-9_.-]")


# ---------------------------------------------------------------------------
def load_config(path):
    cfg = dict(DEFAULTS)
    warnings = []
    if os.path.exists(path):
        ns = {}
        try:
            with open(path, encoding="utf-8") as f:
                exec(compile(f.read(), path, "exec"), ns)
        except Exception as e:
            warnings.append("Error en {} ({}): se usan los valores por defecto".format(path, e))
            ns = {}
        for k, d in DEFAULTS.items():
            if k in ns:
                v = ns[k]
                if isinstance(d, bool):
                    ok = isinstance(v, bool)
                elif isinstance(d, int):
                    ok = isinstance(v, int) and not isinstance(v, bool)
                elif isinstance(d, list):
                    ok = isinstance(v, (list, tuple))
                else:
                    ok = isinstance(v, str)
                if ok:
                    cfg[k] = list(v) if isinstance(d, list) else v
                else:
                    warnings.append("{} = {!r} no es válido: se usa {!r}".format(k, v, d))
    else:
        warnings.append("No se encontró {}: se usan los valores por defecto".format(path))
    cfg["PROTOCOL"] = cfg["PROTOCOL"].upper()
    if cfg["PROTOCOL"] not in ("UDP", "TCP", "BOTH"):
        warnings.append("PROTOCOL = {!r} no es válido: se usa 'BOTH'".format(cfg["PROTOCOL"]))
        cfg["PROTOCOL"] = "BOTH"
    cfg["DATA_SUBDIR"] = SAFE.sub("_", cfg["DATA_SUBDIR"])
    cfg["FILE_PREFIX"] = SAFE.sub("_", cfg["FILE_PREFIX"])
    cfg["FILE_PERIOD"] = cfg["FILE_PERIOD"].upper()
    if cfg["FILE_PERIOD"] not in ("MONTH", "DAY"):
        warnings.append("FILE_PERIOD = {!r} no es válido: se usa 'MONTH'".format(cfg["FILE_PERIOD"]))
        cfg["FILE_PERIOD"] = "MONTH"
    if not 1 <= cfg["LISTEN_PORT"] <= 65535:
        warnings.append("LISTEN_PORT fuera de rango: se usa 5005")
        cfg["LISTEN_PORT"] = 5005
    base = os.path.dirname(os.path.abspath(path))
    cfg["DATA_DIR"] = os.path.abspath(os.path.join(base, os.path.expanduser(cfg["DATA_DIR"])))
    if cfg["LOG_FILE"]:
        cfg["LOG_FILE"] = os.path.join(cfg["DATA_DIR"], os.path.expanduser(cfg["LOG_FILE"]))
    return cfg, warnings


# ---------------------------------------------------------------------------
class Store:
    """Escribe las tramas en los archivos de cada equipo (thread-safe)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.counts = {}      # equipo -> tramas guardadas desde el último resumen
        self.ignored = 0
        self.bad = 0
        os.makedirs(cfg["DATA_DIR"], exist_ok=True)

    def now(self):
        if self.cfg["TIMESTAMP_UTC"]:
            return datetime.datetime.now(datetime.timezone.utc)
        return datetime.datetime.now()

    def stamp(self, t):
        if self.cfg["TIMESTAMP_UTC"]:
            return t.strftime("%Y-%m-%dT%H:%M:%SZ")
        return t.strftime("%Y-%m-%dT%H:%M:%S")

    def parse(self, line):
        """'EMAC01 $WSPC\t...' -> ('EMAC01', '$WSPC', '$WSPC\t...')."""
        line = line.strip("\r\n\x00 ")
        if not line:
            return None
        if line.startswith("$"):
            station, frame = self.cfg["NO_ID_NAME"], line
        else:
            parts = line.split(None, 1)
            if len(parts) < 2 or not parts[1].startswith("$"):
                return None
            station, frame = parts
        tag = re.split(r"[\s,]", frame, 1)[0]
        station = SAFE.sub("_", station)[:40] or self.cfg["NO_ID_NAME"]
        return station, tag, frame

    def save(self, line, ip):
        p = self.parse(line)
        if p is None:
            self.bad += 1
            log("Línea no reconocida de {}: {!r}".format(ip, line[:80]))
            return
        station, tag, frame = p
        if self.cfg["SAVE_FRAMES"] and tag not in self.cfg["SAVE_FRAMES"]:
            self.ignored += 1
            return
        t = self.now()
        period = t.strftime("%Y-%m" if self.cfg["FILE_PERIOD"] == "MONTH" else "%Y-%m-%d")
        name = self.cfg["FILE_PREFIX"] + period
        if self.cfg["SPLIT_BY_FRAME"]:
            name += "_" + tag.lstrip("$")
        folder = os.path.join(self.cfg["DATA_DIR"], station, self.cfg["DATA_SUBDIR"])
        out = self.stamp(t) + "\t"
        if self.cfg["SAVE_SENDER_IP"]:
            out += ip + "\t"
        out += frame + "\n"
        with self.lock:
            os.makedirs(folder, exist_ok=True)
            # Se abre y cierra en cada trama: nada queda en memoria si se corta
            # la luz, y el cambio de mes es automático.
            with open(os.path.join(folder, name + ".txt"), "a", encoding="utf-8") as f:
                f.write(out)
            self.counts[station] = self.counts.get(station, 0) + 1
        if self.cfg["ECHO"]:
            print("{} {} {}".format(self.stamp(t), station, frame), flush=True)

    def summary(self):
        with self.lock:
            c, self.counts = self.counts, {}
            ign, bad = self.ignored, self.bad
            self.ignored = self.bad = 0
        txt = ", ".join("{}: {}".format(k, v) for k, v in sorted(c.items())) or "ninguna"
        log("Resumen: tramas guardadas -> {} | ignoradas {} | no reconocidas {}".format(txt, ign, bad))


# ---------------------------------------------------------------------------
_log_path = None
_log_lock = threading.Lock()


def log(msg):
    line = "{} {}".format(datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    print(line, flush=True)
    if _log_path:
        with _log_lock:
            try:
                with open(_log_path, "a", encoding="utf-8") as f:
                    f.write(line + "\n")
            except OSError:
                pass


# ---------------------------------------------------------------------------
def udp_loop(cfg, store, stop):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((cfg["LISTEN_HOST"], cfg["LISTEN_PORT"]))
    s.settimeout(1.0)
    log("Escuchando UDP en {}:{}".format(cfg["LISTEN_HOST"], cfg["LISTEN_PORT"]))
    while not stop.is_set():
        try:
            data, addr = s.recvfrom(4096)
        except socket.timeout:
            continue
        except OSError as e:
            log("Error UDP: {}".format(e))
            time.sleep(1)
            continue
        for line in data.decode("utf-8", "replace").splitlines():
            if line.strip():
                store.save(line, addr[0])
    s.close()


def tcp_client(conn, addr, cfg, store, stop):
    ip = addr[0]
    log("TCP: se conectó {}:{}".format(ip, addr[1]))
    idle = cfg["TCP_IDLE_TIMEOUT_S"]
    conn.settimeout(1.0)
    buf = b""
    last = time.time()
    try:
        while not stop.is_set():
            try:
                data = conn.recv(4096)
            except socket.timeout:
                if idle and time.time() - last > idle:
                    log("TCP: {} sin datos por {} s, se cierra".format(ip, idle))
                    break
                continue
            if not data:
                break
            last = time.time()
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                if line.strip():
                    store.save(line.decode("utf-8", "replace"), ip)
            if len(buf) > 65536:          # línea absurda: se descarta
                buf = b""
    except OSError as e:
        log("TCP: error con {}: {}".format(ip, e))
    finally:
        if buf.strip():
            store.save(buf.decode("utf-8", "replace"), ip)
        conn.close()
        log("TCP: se desconectó {}".format(ip))


def tcp_loop(cfg, store, stop):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((cfg["LISTEN_HOST"], cfg["LISTEN_PORT"]))
    s.listen(16)
    s.settimeout(1.0)
    log("Escuchando TCP en {}:{}".format(cfg["LISTEN_HOST"], cfg["LISTEN_PORT"]))
    while not stop.is_set():
        try:
            conn, addr = s.accept()
        except socket.timeout:
            continue
        except OSError as e:
            log("Error TCP: {}".format(e))
            time.sleep(1)
            continue
        threading.Thread(target=tcp_client, args=(conn, addr, cfg, store, stop), daemon=True).start()
    s.close()


# ---------------------------------------------------------------------------
def main():
    global _log_path
    ap = argparse.ArgumentParser(description="Receptor de tramas EMAC IMU por Wi-Fi")
    ap.add_argument("--config", default=os.path.join(HERE, "server_config.py"),
                    help="archivo de configuración (por defecto server_config.py)")
    ap.add_argument("--port", type=int, help="sobrescribe LISTEN_PORT")
    ap.add_argument("--data", help="sobrescribe DATA_DIR")
    ap.add_argument("--protocol", choices=["UDP", "TCP", "BOTH"], help="sobrescribe PROTOCOL")
    ap.add_argument("--echo", action="store_true", help="muestra cada trama por pantalla")
    a = ap.parse_args()

    cfg, warnings = load_config(a.config)
    if a.port:
        cfg["LISTEN_PORT"] = a.port
    if a.data:
        cfg["DATA_DIR"] = os.path.abspath(a.data)
        if cfg["LOG_FILE"]:
            cfg["LOG_FILE"] = os.path.join(cfg["DATA_DIR"], os.path.basename(cfg["LOG_FILE"]))
    if a.protocol:
        cfg["PROTOCOL"] = a.protocol
    if a.echo:
        cfg["ECHO"] = True

    store = Store(cfg)
    _log_path = cfg["LOG_FILE"] or None
    log("EMAC IMU 1.6 - servidor receptor. Datos en {}".format(cfg["DATA_DIR"]))
    for w in warnings:
        log("AVISO: " + w)

    stop = threading.Event()

    def on_signal(signum, frame):
        stop.set()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    threads = []
    try:
        if cfg["PROTOCOL"] in ("UDP", "BOTH"):
            threads.append(threading.Thread(target=udp_loop, args=(cfg, store, stop), daemon=True))
        if cfg["PROTOCOL"] in ("TCP", "BOTH"):
            threads.append(threading.Thread(target=tcp_loop, args=(cfg, store, stop), daemon=True))
        for t in threads:
            t.start()
    except OSError as e:
        log("No se pudo abrir el puerto {}: {}".format(cfg["LISTEN_PORT"], e))
        return 1

    every = cfg["SUMMARY_EVERY_MIN"] * 60
    last = time.time()
    while not stop.is_set():
        stop.wait(1.0)
        if not any(t.is_alive() for t in threads):
            log("Los receptores se detuvieron (¿puerto ocupado?)")
            return 1
        if every and time.time() - last >= every:
            store.summary()
            last = time.time()
    store.summary()
    log("Servidor detenido")
    return 0


if __name__ == "__main__":
    sys.exit(main())
