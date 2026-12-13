"""Prueba de robustez de 1.6/1.7 en la PC: corre el firmware sin modificar sobre
olas simuladas e inyecta fallas.

  Período 1 (0-590 s):     limpio                         -> se publica
  Período 2 (590-1180 s):  20 errores de I2C seguidos del MPU, compás
                           congelado 3 s, un error dentro del muestreo
                                                          -> se publica (pérdida < 1 %)
  Período 3 (1180-1770 s): hueco de 10 s sin muestreo     -> se DESCARTA
  Además verifica:
  - que el watchdog solo se alimenta mientras el muestreo funciona,
  - que las líneas de la SD se escriben desde el lazo principal (service),
  - que las salidas analógicas no cambian cuando se descarta un período.

Uso: python3 tests/test_robustez.py firmware   (requiere numpy)
"""
import sys, os, io, time, tempfile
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
import machine


class CountingWDT:
    feeds = 0
    def __init__(self, **k): pass
    def feed(self): CountingWDT.feeds += 1


machine.WDT = CountingWDT
from wavesim import simulate
from libs.settings import cfg
cfg.WATCHDOG_ENABLE = True
cfg.USB_PRINT = True
import libs.imu as imu_mod
imu_mod.WDT = CountingWDT
from libs.imu import IMU

tmp = tempfile.mkdtemp()
os.chdir(tmp)
acc, gyr, mag, tr = simulate(duration=1800, seed=5)
buf = io.StringIO()
real = sys.stdout
sys.stdout = buf
imu = IMU()
ag = imu.accelerometer_gyro
ag.has_sd_card = True
ag.fnamedata = os.path.join(tmp, 'HT-data-000.txt')
ag.fnamestats = os.path.join(tmp, 'WS-data-000.txt')

orig_read = machine.I2C.readfrom_mem_into
fail = {'on': False}
def flaky(self, addr, reg, b):
    if fail['on'] and self.bus == 1:
        raise OSError(5)
    return orig_read(self, addr, reg, b)
machine.I2C.readfrom_mem_into = flaky

orig_update = imu.ahrs.update
boom = {'n': 0}
def bad_update(*a):
    if boom['n'] == 1:
        boom['n'] = 2
        raise ZeroDivisionError("prueba")
    return orig_update(*a)
imu.ahrs.update = bad_update

checks = []
def check(ok, msg):
    checks.append((ok, msg))

sd_lines_before_service = None
duty_after_p2 = None
feeds_gap_start = None
k = 0
N = len(acc)
while k < N:
    t = k * 0.02
    CLK[0] = t
    in_gap = 1300.0 <= t < 1310.0
    fail['on'] = 700.0 <= t < 700.4                    # 20 muestras
    if 800.0 <= t < 803.0:
        machine.STATE['mag'] = (100, 200, 300)          # compás congelado
    else:
        machine.STATE['mag'] = tuple(int(v) for v in mag[k])
    if abs(t - 900.0) < 1e-9:
        boom['n'] = 1
    machine.STATE['acc'] = tuple(int(v) for v in acc[k])
    machine.STATE['gyr'] = tuple(int(v) for v in gyr[k])
    if abs(t - 1300.0) < 1e-9:
        feeds_gap_start = CountingWDT.feeds
    if not in_gap:
        imu.sample(None)
    if sd_lines_before_service is None and ag.sd_queue:
        # Hay líneas encoladas: todavía no deben estar en el archivo
        sd_lines_before_service = os.path.exists(ag.fnamedata)
    imu.service()
    if abs(t - 1309.98) < 1e-6:
        feeds_in_gap = CountingWDT.feeds - feeds_gap_start
    if abs(t - 1250.0) < 1e-9:
        duty_after_p2 = (ag.wave_h.duty_u16(), ag.wave_t.duty_u16(), ag.wave_dir_out.duty_u16())
    k += 1
sys.stdout = real
out = buf.getvalue()

wsts = [l for l in out.splitlines() if l.startswith('$WSTS')]
desc = [l for l in out.splitlines() if 'ESTADÍSTICO DESCARTADO' in l]
ht_console = sum(1 for l in out.splitlines() if l.startswith('$HT'))
ht_file = sum(1 for _ in open(ag.fnamedata)) if os.path.exists(ag.fnamedata) else 0
ws_file = [l for l in open(ag.fnamestats)] if os.path.exists(ag.fnamestats) else []
duty_end = (ag.wave_h.duty_u16(), ag.wave_t.duty_u16(), ag.wave_dir_out.duty_u16())

check(len(wsts) == 2, "se publican 2 períodos ($WSTS = {})".format(len(wsts)))
check(len(desc) == 1, "se descarta 1 período: {}".format(desc[0] if desc else "ninguno"))
check(ag.stats_discarded == 1, "contador de descartes = {}".format(ag.stats_discarded))
check(imu.i2c_errors == 20, "errores de I2C contados = {}".format(imu.i2c_errors))
check(imu.i2c_recoveries >= 3, "recuperaciones de I2C (MPU a los 3 y 10 errores, compás congelado) = {}".format(imu.i2c_recoveries))
check(imu.irq_errors == 1, "error dentro del muestreo contado y el muestreo siguió = {}".format(imu.irq_errors))
check(feeds_in_gap is not None and 0 < feeds_in_gap < 200,
      "watchdog sin alimentar durante el hueco (alimentaciones en 10 s sin muestreo: {}, con muestreo serían ~500)".format(feeds_in_gap))
check(CountingWDT.feeds > 80000, "watchdog alimentado normalmente ({} veces)".format(CountingWDT.feeds))
check(sd_lines_before_service is False, "las líneas de la SD no se escriben dentro del muestreo")
check(ht_file == ht_console and ht_file > 0, "líneas $HT en la SD = consola ({} / {})".format(ht_file, ht_console))
check(sum(1 for l in ws_file if l.startswith('$WSTS')) == 2, "SD: 2 períodos de estadísticos guardados")
check(duty_end == duty_after_p2, "salidas analógicas sin cambios al descartar ({} -> {})".format(duty_after_p2, duty_end))
check('AVISO I2C' in out and 'AVISO muestreo' in out, "avisos por consola de I2C y de muestreo")

for ok, msg in checks:
    print(("OK    " if ok else "FALLA ") + msg)
print("\nTODO OK" if all(ok for ok, _ in checks) else "\nHAY FALLAS")
sys.exit(0 if all(ok for ok, _ in checks) else 1)
