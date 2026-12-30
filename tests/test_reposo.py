"""Prueba en la PC de los límites MIN/MAX_WAVE_HEIGHT_M y MIN/MAX_WAVE_PERIOD_S
aplicados a los estadísticos: fuera de rango (por ejemplo, en reposo), altura,
período y dirección tienen que dar 0 en las salidas analógicas, en las tramas
y en la línea MESH.

Uso: python3 tests/test_reposo.py firmware   (requiere numpy)
"""
import sys, os, io, time
fw = os.path.abspath(sys.argv[1])
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'shim'))
sys.path.insert(0, fw)
CLK = [0.0]
time.ticks_ms = lambda: int(CLK[0] * 1000)
time.ticks_us = lambda: int(CLK[0] * 1e6)
time.ticks_diff = lambda a, b: a - b
time.sleep = lambda s: None
time.sleep_ms = lambda s: None
time.sleep_us = lambda s: None
import numpy as np
import machine
from wavesim import simulate
from libs.settings import cfg
from libs.imu import IMU

QUIETO = dict(hs=0.0001, roll_amp_deg=0.0, snatch=0.0, yaw_walk_deg=0.0, yaw_osc_deg=0.0)
checks = []
def check(ok, msg):
    checks.append((ok, msg))


def run(series, tipo=3, hmin=0.10, hmax=10.0, tmax=40.0):
    """Corre una serie tras otra en el mismo equipo. Devuelve un dict por
    período: tramas y tensión (0..1) de OUT2, OUT3 y OUT4."""
    cfg.MIN_WAVE_HEIGHT_M, cfg.MAX_WAVE_HEIGHT_M, cfg.MAX_WAVE_PERIOD_S = hmin, hmax, tmax
    cfg.TYPE_AN_OUT = tipo
    cfg.UART_MODE = 'MESH'
    CLK[0] = 0.0
    real, sys.stdout = sys.stdout, io.StringIO()
    out = []
    try:
        imu = IMU()
        ag = imu.accelerometer_gyro
        k0 = 0
        for s in series:
            acc, gyr, mag, _ = simulate(**s)
            for k in range(len(acc)):
                CLK[0] = (k0 + k) * 0.02
                machine.STATE['acc'] = tuple(int(v) for v in acc[k])
                machine.STATE['gyr'] = tuple(int(v) for v in gyr[k])
                machine.STATE['mag'] = tuple(int(v) for v in mag[k])
                sys.stdout.seek(0); sys.stdout.truncate(0)
                imu.sample(None)
                imu.service()
                txt = sys.stdout.getvalue()
                if '$WSPC' in txt:
                    p = {l.split()[0][1:]: l.split()[1:] for l in txt.splitlines() if l.startswith('$')}
                    p['pwm'] = [x.duty_u16() / 65535 for x in (ag.wave_dir_out, ag.wave_h, ag.wave_t)]
                    out.append(p)
            k0 += len(acc)
    finally:
        sys.stdout = real
    return out


def nums(v):
    return [float(x) for x in v]


def todo_cero(p):
    st, di, sc = nums(p['WSTS']), nums(p['WDIR']), nums(p['WSPC'])
    # se conservan: t, rumbo, Q y nseg
    return (not any(st[1:10]) and st[11] == 0 and not any(di[1:10]) and not any(sc[1:9])
            and di[10] == 1 and sc[9] == 1 and di[11] > 4 and not any(p['pwm']))


# Reposo: sin umbral reproduce la falla (período > 0 sin olas); con umbral, 0
r = run([dict(QUIETO, duration=610, seed=3)], hmin=0.0)
check(len(r) == 1 and r[0]['pwm'][1] < 0.01 and r[0]['pwm'][2] > 0.1,
      "reposo sin umbral: aparece el período del ruido ({:.1f} s con Hm0 {} m)".format(
          r[0]['pwm'][2] * 50, r[0]['WSPC'][1]))
for tipo in range(5):
    r = run([dict(QUIETO, duration=610, seed=3)], tipo=tipo)
    check(len(r) == 1 and todo_cero(r[0]), "reposo, TYPE_AN_OUT = {}: todo en 0".format(tipo))
check(' '.join(r[0]['MESH'][2:]) == 'H1/3 0.00m Hmax 0.00m T1/3 0.0s Tp 0.0s Dir 0',
      "reposo: línea MESH en 0 ({})".format(' '.join(r[0]['MESH'])))

# Ola por debajo del umbral
r = run([dict(duration=610, hs=0.06, tp=4.0, seed=4, snatch=0.0, roll_amp_deg=1.0)])
check(len(r) == 1 and todo_cero(r[0]), "olas de 6 cm: todo en 0")

# Mar -> reposo -> mar: las salidas vuelven a 0 y después se recuperan
r = run([dict(duration=600, hs=0.8, tp=5.0, seed=5),
         dict(QUIETO, duration=1200, seed=3), dict(duration=1200, hs=0.8, tp=5.0, seed=6)])
pw = [p['pwm'] for p in r]
check(len(r) == 5 and pw[0][1] * 10 > 0.6 and 4 < pw[0][2] * 50 < 7 and pw[0][0] > 0,
      "mar de 0,8 m y 5 s: altura {:.2f} m, período {:.1f} s".format(pw[0][1] * 10, pw[0][2] * 50))
check(todo_cero(r[2]), "después, en reposo: las salidas vuelven a 0")
check(pw[4][1] * 10 > 0.6 and 4 < pw[4][2] * 50 < 7, "al volver el mar, las salidas se recuperan")

# Límites máximos
s = [dict(duration=610, hs=0.8, tp=8.0, seed=7)]
check(all(x > 0 for x in run(s)[0]['pwm'][1:]), "mar de 0,8 m y 8 s: dentro de los límites")
r = run(s, tmax=6.0)[0]
check(not any(r['pwm']) and not any(nums(r['WSPC'])[1:6]), "período mayor que MAX_WAVE_PERIOD_S: salidas y espectro en 0")
r = run(s, hmax=0.5)[0]
check(not any(r['pwm']) and not any(nums(r['WSPC'])[1:6]), "altura mayor que MAX_WAVE_HEIGHT_M: salidas y espectro en 0")

for ok, msg in checks:
    print(("OK    " if ok else "FALLA ") + msg)
print("\nTODO OK" if all(ok for ok, _ in checks) else "\nHAY FALLAS")
sys.exit(0 if all(ok for ok, _ in checks) else 1)
