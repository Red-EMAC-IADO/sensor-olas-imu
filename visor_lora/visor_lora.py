#!/usr/bin/env python3
"""EMAC IMU 1.75 - Visor de olas por LoRa (Meshtastic).

Se conecta a un nodo Meshtastic receptor (por ejemplo un Heltec Wireless
Tracker conectado por USB a la PC), escucha el canal primario y se queda
SOLO con los mensajes de las boyas, los que empiezan con "EMAC":

    EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245

A cada boya le asocia la posición GPS que publica su propio nodo Meshtastic,
guarda todo en archivos mensuales (misma estructura que el servidor Wi-Fi):

    <DATA_DIR>/<ID de la boya>/datos/<FILE_PREFIX><AAAA-MM>.txt

y muestra un mapa web (Leaflet + OpenStreetMap) con cada boya, sus últimos
valores y su historial, en http://localhost:8080 (también desde un celular
conectado a la misma red Wi-Fi, con la IP de la PC).

Uso:
    python3 visor_lora.py --simular           # sin receptor: datos inventados
    python3 visor_lora.py                     # receptor por USB (autodetecta)
    python3 visor_lora.py --puerto /dev/ttyACM0
    python3 visor_lora.py --tcp 192.168.1.50  # nodo Meshtastic con Wi-Fi

El modo real necesita la librería meshtastic (pip install meshtastic, o
uv run --with meshtastic visor_lora.py). El modo --simular usa solo la
biblioteca estándar de Python 3.8 o más nuevo.
"""
import argparse
import csv
import datetime
import io
import json
import math
import os
import random
import re
import signal
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, "static")
VERSION = "1.0"

DEFAULTS = {
    "SERIAL_PORT": "",            # "" = autodetectar el nodo por USB
    "TCP_HOST": "",               # si no está vacío, se conecta por red
    "HTTP_HOST": "0.0.0.0",       # 0.0.0.0 = también lo ven otros equipos de la red
    "HTTP_PORT": 8080,
    "PREFIXES": ["EMAC"],         # solo se guardan los mensajes que empiezan así
    "DATA_DIR": "equipos",
    "DATA_SUBDIR": "datos",
    "FILE_PREFIX": "LORA_",       # LORA_2026-12.txt (el servidor Wi-Fi usa IMU_)
    "TIMESTAMP_UTC": True,
    "HISTORY_DAYS": 7,            # días de historial que se cargan y se muestran
    "STALE_MIN": 30,              # sin datos hace más de esto: boya en gris
    "TILE_URL": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
    "TILE_CACHE": "~/.cache/visor_lora/mosaicos",  # mapas ya vistos (sirven sin Internet)
    "MAP_CENTER": [-38.98, -61.75],   # Bahía Blanca / Monte Hermoso
    "MAP_ZOOM": 9,
    "SIM_PERIOD_S": 5,            # simulación: segundos entre mensajes
    "SIM_DATA_DIR": "equipos_simulacion",
    "LOG_FILE": "visor_lora.log",
}

SAFE = re.compile(r"[^A-Za-z0-9_.-]")
# EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245   (Tp/Dir pueden ser --)
MSG_RE = re.compile(
    r"^(?P<id>\S+)\s+#(?P<seq>\d+)\s+H1/3\s+(?P<h13>[-\d.]+)m\s+Hmax\s+(?P<hmax>[-\d.]+)m"
    r"\s+T1/3\s+(?P<t13>[-\d.]+)s\s+Tp\s+(?P<tp>[-\d.]+s|--)\s+Dir\s+(?P<dir>[-\d.]+|--)")


def log(msg):
    line = "{} {}".format(datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), msg)
    print(line, flush=True)
    if LOG_PATH:
        try:
            with open(LOG_PATH, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        except OSError:
            pass


LOG_PATH = None


# ---------------------------------------------------------------------------
def load_config(path):
    """Lee el archivo de configuración (Python) y valida los tipos."""
    cfg = dict(DEFAULTS)
    if not os.path.exists(path):
        return cfg
    ns = {}
    try:
        with open(path, encoding="utf-8") as f:
            exec(compile(f.read(), path, "exec"), ns)
    except Exception as e:
        print("Error en {} ({}): se usan los valores por defecto".format(path, e))
        return cfg
    for k, d in DEFAULTS.items():
        if k not in ns:
            continue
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
            print("Aviso: {} = {!r} no es válido, se usa {!r}".format(k, v, d))
    return cfg


def parse_message(text):
    """'EMAC01 #12 H1/3 1.32m ...' -> dict con los valores (None si falta)."""
    m = MSG_RE.match(text.strip())
    if not m:
        return None

    def num(s):
        s = s.rstrip("s")
        try:
            return float(s)
        except ValueError:
            return None
    d = m.groupdict()
    return {
        "id": d["id"], "seq": int(d["seq"]),
        "h13": num(d["h13"]), "hmax": num(d["hmax"]), "t13": num(d["t13"]),
        "tp": None if d["tp"] == "--" else num(d["tp"]),
        "dir": None if d["dir"] == "--" else num(d["dir"]),
    }


def packet_position(pos):
    """Posición de un paquete Meshtastic (acepta grados o enteros 1e-7)."""
    lat, lon = pos.get("latitude"), pos.get("longitude")
    if lat is None and "latitudeI" in pos:
        lat = pos["latitudeI"] * 1e-7
    if lon is None and "longitudeI" in pos:
        lon = pos["longitudeI"] * 1e-7
    if lat is None or lon is None or (lat == 0 and lon == 0):
        return None
    return {"lat": round(lat, 6), "lon": round(lon, 6), "alt": pos.get("altitude")}


# ---------------------------------------------------------------------------
class Store:
    """Estado de las boyas + archivos mensuales. Todo protegido con un lock."""

    def __init__(self, cfg, data_dir):
        self.cfg = cfg
        self.data_dir = data_dir
        self.lock = threading.Lock()
        self.buoys = {}          # id -> {id, node, last, pos, hist[], track[]}
        self.node_pos = {}       # nodo Meshtastic -> última posición
        self.node_buoy = {}      # nodo Meshtastic -> id de boya
        self.stats = {"emac": 0, "ignored": 0, "bad": 0, "pos": 0}
        self.link = {"mode": "", "state": "iniciando", "detail": ""}
        os.makedirs(data_dir, exist_ok=True)

    # -- utilidades --------------------------------------------------------
    def stamp(self, t):
        if self.cfg["TIMESTAMP_UTC"]:
            return datetime.datetime.fromtimestamp(t, datetime.timezone.utc).strftime(
                "%Y-%m-%dT%H:%M:%SZ")
        return datetime.datetime.fromtimestamp(t).strftime("%Y-%m-%dT%H:%M:%S")

    def file_for(self, buoy, t):
        d = (datetime.datetime.fromtimestamp(t, datetime.timezone.utc)
             if self.cfg["TIMESTAMP_UTC"] else datetime.datetime.fromtimestamp(t))
        folder = os.path.join(self.data_dir, buoy, self.cfg["DATA_SUBDIR"])
        return folder, os.path.join(folder, self.cfg["FILE_PREFIX"] + d.strftime("%Y-%m") + ".txt")

    def write(self, buoy, t, fields):
        folder, path = self.file_for(buoy, t)
        os.makedirs(folder, exist_ok=True)
        # Se abre y cierra en cada línea: nada queda en memoria si se corta la luz.
        with open(path, "a", encoding="utf-8") as f:
            f.write(self.stamp(t) + "\t" + "\t".join(str(x) for x in fields) + "\n")

    def buoy(self, bid):
        b = self.buoys.get(bid)
        if b is None:
            b = {"id": bid, "node": None, "last": None, "pos": None, "hist": [], "track": []}
            self.buoys[bid] = b
        return b

    def _set_pos(self, b, pos, t, save):
        if b["pos"] and b["pos"]["lat"] == pos["lat"] and b["pos"]["lon"] == pos["lon"]:
            b["pos"]["t"] = t
            return
        b["pos"] = dict(pos, t=t)
        b["track"].append([t, pos["lat"], pos["lon"]])
        if save:
            self.write(b["id"], t, ["$POS", b["node"] or "-", pos["lat"], pos["lon"],
                                    "" if pos.get("alt") is None else pos["alt"]])

    # -- entradas desde Meshtastic -------------------------------------------
    def on_text(self, text, node, t, snr=None, rssi=None, save=True):
        text = (text or "").strip()
        if not any(text.startswith(p) for p in self.cfg["PREFIXES"]):
            with self.lock:
                self.stats["ignored"] += 1
            return False
        m = parse_message(text)
        with self.lock:
            if m is None:
                self.stats["bad"] += 1
                bid = SAFE.sub("_", text.split()[0])[:40]
                if save:
                    self.write(bid, t, ["$MESH", text, node or "-", "", ""])
                log("Mensaje EMAC no reconocido de {}: {!r}".format(node, text[:80]))
                return False
            bid = SAFE.sub("_", m["id"])[:40]
            b = self.buoy(bid)
            if node:
                b["node"] = node
                self.node_buoy[node] = bid
            m.update(t=t, snr=snr, rssi=rssi)
            b["last"] = m
            b["hist"].append(m)
            self.stats["emac"] += 1
            if save:
                self.write(bid, t, ["$MESH", text, node or "-",
                                    "" if snr is None else snr, "" if rssi is None else rssi])
            # si la posición del nodo llegó antes que el primer mensaje
            if node and node in self.node_pos:
                p = self.node_pos[node]
                if not b["pos"] or b["pos"]["t"] < p["t"]:
                    self._set_pos(b, p, p["t"], save)
        log("{} #{}  H1/3 {} m  Hmax {} m  T1/3 {} s  Tp {}  Dir {}  (nodo {}, SNR {}, RSSI {})".format(
            bid, m["seq"], m["h13"], m["hmax"], m["t13"], m["tp"], m["dir"], node, snr, rssi))
        return True

    def on_position(self, node, pos, t, save=True):
        p = packet_position(pos or {})
        if p is None or not node:
            return
        with self.lock:
            self.stats["pos"] += 1
            self.node_pos[node] = dict(p, t=t)
            bid = self.node_buoy.get(node)
            if bid:
                self._set_pos(self.buoys[bid], p, t, save)

    # -- historial guardado --------------------------------------------------
    def load_history(self):
        """Lee los archivos de los últimos HISTORY_DAYS días."""
        t_min = time.time() - self.cfg["HISTORY_DAYS"] * 86400
        n = 0
        if not os.path.isdir(self.data_dir):
            return
        for bid in sorted(os.listdir(self.data_dir)):
            folder = os.path.join(self.data_dir, bid, self.cfg["DATA_SUBDIR"])
            if not os.path.isdir(folder):
                continue
            files = sorted(f for f in os.listdir(folder)
                           if f.startswith(self.cfg["FILE_PREFIX"]) and f.endswith(".txt"))
            for name in files[-2:]:            # este mes y el anterior
                with open(os.path.join(folder, name), encoding="utf-8", errors="replace") as f:
                    for line in f:
                        n += self._load_line(line.rstrip("\n").split("\t"), t_min)
        with self.lock:
            for b in self.buoys.values():
                b["hist"].sort(key=lambda m: m["t"])
                b["track"].sort()
        log("Historial: {} líneas de {} boya(s) desde {}".format(n, len(self.buoys), self.data_dir))

    def _load_line(self, f, t_min):
        if len(f) < 3:
            return 0
        try:
            s = f[0]
            fmt = "%Y-%m-%dT%H:%M:%SZ" if s.endswith("Z") else "%Y-%m-%dT%H:%M:%S"
            d = datetime.datetime.strptime(s, fmt)
            if s.endswith("Z"):
                d = d.replace(tzinfo=datetime.timezone.utc)
            t = d.timestamp()
        except ValueError:
            return 0
        if t < t_min:
            return 0
        if f[1] == "$MESH":
            m = parse_message(f[2])
            if m is None:
                return 0
            node = f[3] if len(f) > 3 and f[3] != "-" else None

            def fl(i):
                try:
                    return float(f[i]) if len(f) > i and f[i] != "" else None
                except ValueError:
                    return None
            m.update(t=t, snr=fl(4), rssi=fl(5))
            with self.lock:
                b = self.buoy(SAFE.sub("_", m["id"])[:40])
                b["hist"].append(m)
                if b["last"] is None or b["last"]["t"] <= t:
                    b["last"] = m
                if node:
                    b["node"] = node
                    self.node_buoy[node] = b["id"]
            return 1
        if f[1] == "$POS" and len(f) >= 5:
            try:
                p = {"lat": float(f[3]), "lon": float(f[4])}
            except ValueError:
                return 0
            with self.lock:
                bid = None
                for k, b in self.buoys.items():
                    if b["node"] == f[2]:
                        bid = k
                if bid is None:
                    return 0
                b = self.buoys[bid]
                b["track"].append([t, p["lat"], p["lon"]])
                if b["pos"] is None or b["pos"]["t"] <= t:
                    b["pos"] = dict(p, alt=None, t=t)
            return 1
        return 0

    # -- salida para la página -------------------------------------------------
    def snapshot(self):
        t_min = time.time() - self.cfg["HISTORY_DAYS"] * 86400
        with self.lock:
            out = []
            for b in sorted(self.buoys.values(), key=lambda x: x["id"]):
                hist = [m for m in b["hist"] if m["t"] >= t_min]
                out.append({
                    "id": b["id"], "node": b["node"], "last": b["last"], "pos": b["pos"],
                    "hist": [[m["t"], m["h13"], m["hmax"], m["t13"], m["tp"], m["dir"]] for m in hist],
                    "track": [p for p in b["track"] if p[0] >= t_min][-500:],
                })
            return {"now": time.time(), "buoys": out, "stats": dict(self.stats),
                    "link": dict(self.link), "stale_min": self.cfg["STALE_MIN"],
                    "center": self.cfg["MAP_CENTER"], "zoom": self.cfg["MAP_ZOOM"],
                    "version": VERSION}

    def csv(self, bid):
        with self.lock:
            b = self.buoys.get(bid)
            rows = list(b["hist"]) if b else []
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["fecha_utc", "boya", "seq", "H1/3_m", "Hmax_m", "T1/3_s", "Tp_s", "Dir_grados",
                    "SNR_dB", "RSSI_dBm"])
        for m in rows:
            w.writerow([self.stamp(m["t"]), bid, m["seq"], m["h13"], m["hmax"], m["t13"],
                        "" if m["tp"] is None else m["tp"], "" if m["dir"] is None else m["dir"],
                        "" if m.get("snr") is None else m["snr"],
                        "" if m.get("rssi") is None else m["rssi"]])
        return buf.getvalue()


# ---------------------------------------------------------------------------
class MeshReceiver:
    """Conexión real a un nodo Meshtastic (USB o red), con reconexión."""

    def __init__(self, cfg, store, stop):
        self.cfg, self.store, self.stop = cfg, store, stop
        self.iface = None
        self.lost = threading.Event()

    def _status(self, state, detail=""):
        with self.store.lock:
            self.store.link.update(state=state, detail=detail)

    # Hora de recepción = reloj de la PC (el del nodo receptor puede no estar en hora).
    def _on_text(self, packet, interface=None):
        try:
            d = packet.get("decoded", {})
            self.store.on_text(d.get("text", ""), packet.get("fromId"),
                               time.time(),
                               packet.get("rxSnr"), packet.get("rxRssi"))
        except Exception as e:                       # nunca tirar el hilo de la librería
            log("Error procesando texto: {!r}".format(e))

    def _on_position(self, packet, interface=None):
        try:
            d = packet.get("decoded", {})
            self.store.on_position(packet.get("fromId"), d.get("position"),
                                   time.time())
        except Exception as e:
            log("Error procesando posición: {!r}".format(e))

    def _on_lost(self, interface=None):
        self.lost.set()

    def _seed_nodes(self):
        """Posiciones que el nodo receptor ya conoce (las guarda su base de nodos)."""
        for nid, n in (getattr(self.iface, "nodes", None) or {}).items():
            p = n.get("position")
            if p:
                self.store.on_position(nid, p, p.get("time") or n.get("lastHeard") or time.time(),
                                       save=False)

    def run(self):
        try:
            from pubsub import pub
            import meshtastic.serial_interface
            import meshtastic.tcp_interface
            import meshtastic.util
        except ImportError:
            log("Falta la librería meshtastic. Instalala con:  pip install meshtastic"
                "   (o corré: uv run --with meshtastic visor_lora.py)")
            self._status("error", "falta la librería meshtastic")
            return
        pub.subscribe(self._on_text, "meshtastic.receive.text")
        pub.subscribe(self._on_position, "meshtastic.receive.position")
        pub.subscribe(self._on_lost, "meshtastic.connection.lost")
        where = self.cfg["TCP_HOST"] or self.cfg["SERIAL_PORT"] or "USB (autodetección)"
        with self.store.lock:
            self.store.link["mode"] = "Meshtastic " + where
        wait = 5
        while not self.stop.is_set():
            self.lost.clear()
            self._status("conectando", where)
            try:
                if self.cfg["TCP_HOST"]:
                    self.iface = meshtastic.tcp_interface.TCPInterface(self.cfg["TCP_HOST"])
                else:
                    port = self.cfg["SERIAL_PORT"]
                    if not port:
                        ports = meshtastic.util.findPorts(True)
                        if not ports:
                            raise RuntimeError("no hay ningún nodo Meshtastic conectado por USB")
                        if len(ports) > 1:
                            log("Hay varios puertos {}: se usa {} (elegí otro con --puerto)".format(
                                ports, ports[0]))
                        port = ports[0]
                    self.iface = meshtastic.serial_interface.SerialInterface(port)
                me = self.iface.getMyNodeInfo() or {}
                name = (me.get("user") or {}).get("longName", "")
                log("Conectado al nodo receptor {} ({})".format(name, where))
                self._status("conectado", name)
                self._seed_nodes()
                wait = 5
                while not self.stop.is_set() and not self.lost.wait(1):
                    pass
                if self.lost.is_set():
                    log("Se perdió la conexión con el nodo receptor")
            except Exception as e:
                log("No se pudo conectar a {}: {}".format(where, e))
                self._status("sin conexión", str(e)[:120])
            finally:
                try:
                    if self.iface:
                        self.iface.close()
                except Exception:
                    pass
                self.iface = None
            if not self.stop.is_set():
                self._status("reintentando", "en {} s".format(wait))
                self.stop.wait(wait)
                wait = min(wait * 2, 60)


# ---------------------------------------------------------------------------
class Simulator:
    """Inventa mensajes y posiciones de 3 boyas para probar el visor sin receptor.

    Los paquetes tienen la misma forma que los de la librería meshtastic y pasan
    por las mismas funciones que los reales (filtro, lectura, guardado, mapa).
    """
    BUOYS = [  # id, nodo, lat, lon, H1/3 media, dirección media
        ("EMAC01", "!a1b2c301", -39.045, -61.280, 1.3, 160),   # frente a Monte Hermoso
        ("EMAC02", "!a1b2c302", -39.020, -61.640, 0.9, 150),   # Pehuen Có
        ("EMAC03", "!a1b2c303", -38.900, -62.050, 0.5, 120),   # canal de Bahía Blanca
    ]
    CHAT = ["Hola, ¿alguien en el canal?", "Salimos del puerto a las 7", "Lancha 3: todo ok"]

    def __init__(self, cfg, store, stop):
        self.cfg, self.store, self.stop = cfg, store, stop
        self.seq = {b[0]: 0 for b in self.BUOYS}
        self.rng = random.Random(1)

    def values(self, b, t):
        bid, _, _, _, hm, dm = b
        k = t / 3600.0                                  # horas
        ph = sum(map(ord, bid))
        h13 = max(0.15, hm * (1 + 0.35 * math.sin(k / 3.0 + ph)) + self.rng.gauss(0, 0.05))
        t13 = 5.5 + 2.5 * h13 ** 0.5 + self.rng.gauss(0, 0.3)
        tp = t13 * 1.3 + self.rng.gauss(0, 0.4)
        d = (dm + 25 * math.sin(k / 5.0 + ph) + self.rng.gauss(0, 6)) % 360
        return h13, h13 * self.rng.uniform(1.5, 1.9), t13, tp, d

    def text(self, b, t):
        h13, hmax, t13, tp, d = self.values(b, t)
        self.seq[b[0]] += 1
        tp_s = "--" if self.rng.random() < 0.05 else "{:.1f}s".format(tp)
        d_s = "--" if self.rng.random() < 0.05 else "{:.0f}".format(d)
        return "{} #{} H1/3 {:.2f}m Hmax {:.2f}m T1/3 {:.1f}s Tp {} Dir {}".format(
            b[0], self.seq[b[0]], h13, hmax, t13, tp_s, d_s)

    def position(self, b, t):
        k = t / 3600.0
        # la boya borneando alrededor del fondeo (radio ~40 m)
        return {"latitude": b[2] + 0.00035 * math.sin(k * 0.8),
                "longitude": b[3] + 0.00045 * math.cos(k * 0.8), "altitude": 2}

    def deliver(self, b, t, txt):
        pkt = {"fromId": b[1], "rxTime": int(t), "rxSnr": round(self.rng.uniform(-8, 9), 1),
               "rxRssi": self.rng.randint(-120, -80), "decoded": {"text": txt}}
        self.store.on_text(pkt["decoded"]["text"], pkt["fromId"], pkt["rxTime"],
                           pkt["rxSnr"], pkt["rxRssi"])

    def run(self):
        with self.store.lock:
            self.store.link.update(mode="SIMULACIÓN", state="simulando", detail="3 boyas inventadas")
        now = time.time()
        # 12 h de historial previo (un mensaje cada 10 min), si no hay datos guardados
        if not self.store.buoys:
            for i in range(72, 0, -1):
                t = now - i * 600
                for b in self.BUOYS:
                    if i == 72:
                        self.store.on_position(b[1], self.position(b, t), t)
                    if b[0] == "EMAC03" and i < 12:
                        continue                 # EMAC03 "callada" las últimas 2 h
                    self.deliver(b, t, self.text(b, t))
        else:
            for b in self.BUOYS:
                hb = self.store.buoys.get(b[0])
                if hb and hb["last"]:
                    self.seq[b[0]] = hb["last"]["seq"]
        silent = "EMAC03"
        n = 0
        while not self.stop.wait(self.cfg["SIM_PERIOD_S"]):
            n += 1
            b = self.BUOYS[n % len(self.BUOYS)]
            t = time.time()
            if n % 4 == 0:
                self.store.on_position(b[1], self.position(b, t), t)
            if n % 7 == 0:                               # un mensaje que NO es de las boyas
                self.store.on_text(self.rng.choice(self.CHAT), "!00c0ffee", t)
            if b[0] == silent and n < 60:
                continue                 # unos 5 min en gris: así se ve una boya sin datos
            self.deliver(b, t, self.text(b, t))


# ---------------------------------------------------------------------------
TILE_RE = re.compile(r"^/mosaicos/(\d{1,2})/(\d{1,7})/(\d{1,7})\.png$")
MIME = {".html": "text/html; charset=utf-8", ".js": "application/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".png": "image/png", ".svg": "image/svg+xml"}


def make_handler(cfg, store, tile_dir):
    class Handler(BaseHTTPRequestHandler):
        server_version = "visor-lora/" + VERSION

        def log_message(self, fmt, *args):     # sin ruido en la consola
            pass

        def send(self, code, body, ctype, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            path = u.path
            try:
                if path == "/api/estado":
                    body = json.dumps(store.snapshot(), allow_nan=False).encode()
                    return self.send(200, body, "application/json", {"Cache-Control": "no-store"})
                if path == "/api/csv":
                    bid = SAFE.sub("_", (parse_qs(u.query).get("id") or [""])[0])[:40]
                    return self.send(200, store.csv(bid).encode("utf-8"), "text/csv; charset=utf-8",
                                     {"Content-Disposition":
                                      'attachment; filename="{}_lora.csv"'.format(bid)})
                m = TILE_RE.match(path)
                if m:
                    return self.tile(*m.groups())
                if path == "/":
                    path = "/index.html"
                f = os.path.normpath(os.path.join(STATIC, path.lstrip("/")))
                if not f.startswith(STATIC + os.sep) or not os.path.isfile(f):
                    return self.send(404, b"no encontrado", "text/plain")
                with open(f, "rb") as fh:
                    return self.send(200, fh.read(),
                                     MIME.get(os.path.splitext(f)[1], "application/octet-stream"))
            except (BrokenPipeError, ConnectionResetError):
                pass

        def tile(self, z, x, y):
            """Mosaico del mapa: de la copia local o de Internet (y se guarda)."""
            f = os.path.join(tile_dir, z, x, y + ".png")
            if os.path.isfile(f):
                with open(f, "rb") as fh:
                    return self.send(200, fh.read(), "image/png", {"Cache-Control": "max-age=86400"})
            url = cfg["TILE_URL"].format(z=z, x=x, y=y)
            try:
                req = urllib.request.Request(url, headers={"User-Agent": "EMAC-visor-lora/" + VERSION})
                with urllib.request.urlopen(req, timeout=8) as r:
                    data = r.read()
            except Exception:
                return self.send(404, b"", "image/png")   # sin Internet y sin copia: gris
            os.makedirs(os.path.dirname(f), exist_ok=True)
            with open(f + ".tmp", "wb") as fh:
                fh.write(data)
            os.replace(f + ".tmp", f)
            return self.send(200, data, "image/png", {"Cache-Control": "max-age=86400"})
    return Handler


def local_ips():
    import socket
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(ips)


# ---------------------------------------------------------------------------
def main():
    global LOG_PATH
    ap = argparse.ArgumentParser(description="Visor de olas por LoRa (Meshtastic) - EMAC IMU 1.75")
    ap.add_argument("--config", default=os.path.join(HERE, "visor_config.py"),
                    help="archivo de configuración (por defecto visor_config.py)")
    ap.add_argument("--simular", action="store_true", help="sin receptor: boyas inventadas")
    ap.add_argument("--puerto", help="puerto serie del nodo receptor, p. ej. /dev/ttyACM0")
    ap.add_argument("--tcp", help="IP o nombre de un nodo Meshtastic con Wi-Fi")
    ap.add_argument("--http", type=int, help="puerto de la página web (por defecto 8080)")
    ap.add_argument("--datos", help="carpeta de datos (por defecto equipos/)")
    a = ap.parse_args()

    cfg = load_config(a.config)
    if a.puerto:
        cfg["SERIAL_PORT"] = a.puerto
    if a.tcp:
        cfg["TCP_HOST"] = a.tcp
    if a.http:
        cfg["HTTP_PORT"] = a.http
    data_dir = a.datos or (cfg["SIM_DATA_DIR"] if a.simular else cfg["DATA_DIR"])
    data_dir = os.path.join(HERE, os.path.expanduser(data_dir))   # relativa = junto al programa
    tile_dir = os.path.join(HERE, os.path.expanduser(cfg["TILE_CACHE"]))
    os.makedirs(data_dir, exist_ok=True)
    LOG_PATH = os.path.join(data_dir, cfg["LOG_FILE"])

    log("Visor de olas LoRa {} - datos en {}".format(VERSION, data_dir))
    store = Store(cfg, data_dir)
    store.load_history()
    stop = threading.Event()

    srv = ThreadingHTTPServer((cfg["HTTP_HOST"], cfg["HTTP_PORT"]), make_handler(cfg, store, tile_dir))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    log("Mapa: http://localhost:{}".format(cfg["HTTP_PORT"]))
    if cfg["HTTP_HOST"] == "0.0.0.0":
        for ip in local_ips():
            log("Desde un celular en la misma red: http://{}:{}".format(ip, cfg["HTTP_PORT"]))

    worker = (Simulator if a.simular else MeshReceiver)(cfg, store, stop)
    th = threading.Thread(target=worker.run, daemon=True)
    th.start()

    def on_signal(signum, frame):
        stop.set()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    while not stop.wait(1):
        pass
    log("Cerrando")
    srv.shutdown()
    th.join(timeout=3)


if __name__ == "__main__":
    main()
