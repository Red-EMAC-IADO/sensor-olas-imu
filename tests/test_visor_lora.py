#!/usr/bin/env python3
"""Prueba del visor de olas por LoRa (visor_lora/visor_lora.py), sin receptor.

Comprueba: lectura de la línea que manda la Pico en modo MESH, filtro de
mensajes que no son de las boyas, posición del nodo (antes y después del
primer mensaje), archivo mensual, recarga del historial, CSV y la página web.

Uso:  python3 tests/test_visor_lora.py [carpeta visor_lora]
"""
import json
import os
import sys
import tempfile
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VISOR = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "visor_lora")
sys.path.insert(0, VISOR)
import visor_lora as v  # noqa: E402

fails = 0


def check(cond, msg):
    global fails
    print(("ok    " if cond else "FALLA ") + msg)
    if not cond:
        fails += 1


# 1) Lectura de la línea (formato de firmware/libs/accelerometer_gyro.py, mesh_send)
m = v.parse_message("EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245")
check(m == {"id": "EMAC01", "seq": 12, "h13": 1.32, "hmax": 2.41, "t13": 7.2, "tp": 9.8, "dir": 245.0},
      "lee la línea completa")
m = v.parse_message("EMAC02 #3 H1/3 0.40m Hmax 0.70m T1/3 5.1s Tp -- Dir --")
check(m and m["tp"] is None and m["dir"] is None, "Tp y Dir '--' quedan vacíos")
check(v.parse_message("EMAC01 hola") is None, "rechaza un texto EMAC mal formado")

# 2) Store: filtro, posición, archivo
tmp = tempfile.mkdtemp()
cfg = dict(v.DEFAULTS)
s = v.Store(cfg, tmp)
t0 = 1797000000            # 2026-12-11 14:40 UTC
s.on_position("!aa", {"latitudeI": -390450000, "longitudeI": -612800000, "altitude": 2}, t0)
check(not s.on_text("Hola desde la lancha", "!bb", t0), "ignora mensajes que no empiezan con EMAC")
check(s.on_text("EMAC01 #1 H1/3 1.00m Hmax 1.80m T1/3 7.0s Tp 9.0s Dir 160", "!aa", t0 + 10, 5.5, -100),
      "acepta el mensaje EMAC")
b = s.buoys.get("EMAC01")
check(b is not None and b["pos"] and abs(b["pos"]["lat"] + 39.045) < 1e-6,
      "asocia la posición que llegó ANTES del primer mensaje")
s.on_position("!aa", {"latitude": -39.046, "longitude": -61.281}, t0 + 20)
check(abs(b["pos"]["lon"] + 61.281) < 1e-6 and len(b["track"]) == 2, "actualiza la posición y el recorrido")
s.on_position("!cc", {"latitude": -38.0, "longitude": -57.5}, t0 + 20)
check("!cc" not in s.node_buoy and len(s.buoys) == 1, "la posición de otro nodo no crea boyas")
check(s.stats["ignored"] == 1 and s.stats["emac"] == 1, "contadores")

path = os.path.join(tmp, "EMAC01", "datos", "LORA_2026-12.txt")
check(os.path.isfile(path), "archivo mensual <DATA_DIR>/EMAC01/datos/LORA_2026-12.txt")
lines = open(path, encoding="utf-8").read().splitlines()
check(lines[0].split("\t")[:3] == ["2026-12-11T14:40:10Z", "$MESH",
                                   "EMAC01 #1 H1/3 1.00m Hmax 1.80m T1/3 7.0s Tp 9.0s Dir 160"],
      "línea $MESH con hora UTC de recepción")
check(any(l.split("\t")[1] == "$POS" for l in lines), "guarda las posiciones ($POS)")

# 3) Recarga del historial
cfg2 = dict(cfg, HISTORY_DAYS=100000)
s2 = v.Store(cfg2, tmp)
s2.load_history()
b2 = s2.buoys.get("EMAC01")
check(b2 and len(b2["hist"]) == 1 and b2["pos"] and abs(b2["pos"]["lon"] + 61.281) < 1e-6,
      "recupera mensajes y última posición al reiniciar")
check("EMAC01" in s2.csv("EMAC01").splitlines()[1], "CSV")

# 4) Página web y API
srv = v.ThreadingHTTPServer(("127.0.0.1", 0), v.make_handler(cfg2, s2, os.path.join(tmp, "mos")))
threading.Thread(target=srv.serve_forever, daemon=True).start()
base = "http://127.0.0.1:{}".format(srv.server_address[1])
st = json.load(urllib.request.urlopen(base + "/api/estado"))
check(st["buoys"][0]["id"] == "EMAC01" and len(st["buoys"][0]["hist"]) == 1, "/api/estado")
html = urllib.request.urlopen(base + "/").read().decode()
check("leaflet/leaflet.js" in html and "app.js" in html, "página principal")
check(urllib.request.urlopen(base + "/leaflet/leaflet.js").status == 200, "Leaflet incluido (sin Internet)")
try:
    urllib.request.urlopen(base + "/../visor_lora.py")
    check(False, "no sirve archivos fuera de static/")
except Exception:
    check(True, "no sirve archivos fuera de static/")
srv.shutdown()

# 5) Simulación: 12 h de historial y una boya callada
s3 = v.Store(dict(cfg, SIM_PERIOD_S=3600), tempfile.mkdtemp())
stop = threading.Event()
sim = v.Simulator(s3.cfg, s3, stop)
th = threading.Thread(target=sim.run, daemon=True)
th.start()
time.sleep(1.5)
stop.set()
check(len(s3.buoys) == 3 and len(s3.buoys["EMAC01"]["hist"]) == 72, "simulación: 3 boyas, 12 h")
check(time.time() - s3.buoys["EMAC03"]["last"]["t"] > 3600, "simulación: EMAC03 sin datos recientes")

print("\n{} falla(s)".format(fails) if fails else "\nTodo bien")
sys.exit(1 if fails else 0)
