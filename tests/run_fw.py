"""Corre un firmware (carpeta con libs/) sobre una serie simulada.
Uso: python3 run_fw.py <carpeta_firmware> <serie.npz> <salida.json>"""
import sys, os, io, json, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
fw, series, out = sys.argv[1:4]
sys.path.insert(0, os.path.join(HERE, 'shim'))
sys.path.insert(0, os.path.abspath(fw))
CLK = [0.0]
time.ticks_ms = lambda: int(CLK[0] * 1000)
time.ticks_us = lambda: int(CLK[0] * 1e6)
time.ticks_diff = lambda a, b: a - b
time.sleep = lambda s: None
time.sleep_ms = lambda s: None
import machine
d = np.load(series)
acc, gyr, mag = d['acc'], d['gyr'], d['mag']
os.chdir(os.environ.get('SIMCWD', '/tmp'))
buf = io.StringIO()
real = sys.stdout
from libs.imu import IMU
sys.stdout = buf
imu = IMU()
t0 = time.perf_counter()
errors = []
for k in range(len(acc)):
    CLK[0] = k * 0.02
    machine.STATE['acc'] = tuple(int(v) for v in acc[k])
    machine.STATE['gyr'] = tuple(int(v) for v in gyr[k])
    machine.STATE['mag'] = tuple(int(v) for v in mag[k])
    try:
        imu.sample(None)
        if hasattr(imu, 'service'):
            imu.service()
    except Exception as e:
        errors.append('%.0f s: %r' % (CLK[0], e))
sys.stdout = real
res = {'WSTS': [], 'WDIR': [], 'WSPC': [], 'HT': [], 'cpu_s': time.perf_counter() - t0, 'errors': errors}
for line in buf.getvalue().splitlines():
    for tag in ('WSTS', 'WDIR', 'WSPC', 'HT'):
        if line.startswith('$' + tag):
            res[tag].append([float(x) for x in line.split()[1:]])
res['UART'] = ''.join(getattr(machine, 'UART_LOG', []))
json.dump(res, open(out, 'w'))
print(fw, 'ok', len(res['WSTS']), 'stats', round(res['cpu_s'], 1), 's')
