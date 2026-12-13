#!/usr/bin/env python3
"""Simula uno o varios sensores EMAC mandando tramas al servidor, igual que
libs/wifi_link.py del firmware ("<ID> <TAG>\\t<datos>\\n"). Sirve para probar
emac_server.py sin la boya.

Uso:  python3 simular_sensor.py [--host 127.0.0.1] [--port 5005]
                                [--protocol UDP|TCP] [--id EMAC01] [--n 5]
"""
import argparse, random, socket, time

ap = argparse.ArgumentParser()
ap.add_argument("--host", default="127.0.0.1")
ap.add_argument("--port", type=int, default=5005)
ap.add_argument("--protocol", default="UDP", choices=["UDP", "TCP"])
ap.add_argument("--id", default="EMAC01")
ap.add_argument("--n", type=int, default=5, help="cantidad de olas $HT")
ap.add_argument("--pausa", type=float, default=0.2, help="segundos entre tramas")
a = ap.parse_args()

def frames():
    t = 0.0
    for i in range(a.n):
        t += random.uniform(4, 7)
        h, T = random.uniform(0.5, 1.5), random.uniform(4, 7)
        yield "$HT\t{:.1f}\t{}\t{:.2f}\t{:.2f}\t{:.0f}".format(t, i + 1, h, T, random.uniform(150, 170))
    yield "$WSTS\t{:.1f}\t1.10\t6.1\t160\t1.40\t6.5\t158\t1.62\t6.8\t160\t12.0\t159".format(t)
    yield "$WDIR\t{:.1f}\t159\t161\t28.0\t0.80\t0.90\t1.05\t6.4\t157\t0.75\t0\t9\t12.0".format(t)
    yield "$WSPC\t{:.1f}\t1.05\t6.4\t5.6\t5.2\t6.0\t1.10\t6.1\t0.078\t0\t9".format(t)

addr = (a.host, a.port)
if a.protocol == "TCP":
    s = socket.create_connection(addr, timeout=5)
else:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for f in frames():
    data = ((a.id + " ") if a.id else "") + f + "\n"
    if a.protocol == "TCP":
        s.sendall(data.encode())
    else:
        s.sendto(data.encode(), addr)
    print("enviada:", data.strip())
    time.sleep(a.pausa)
s.close()
