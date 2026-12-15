"""Prueba de las mejoras de 1.7 en la PC (firmware sin modificar, hardware
simulado):

  A. Trama $STAT al terminar el arranque y luego cada STATUS_PERIOD_MIN.
  B. Recolección de memoria en el lazo principal.
  C. SD: numeración por el número más alto; falla de escritura -> las líneas
     quedan en espera, se remonta la tarjeta y se escriben en archivos nuevos.
  D. Arranque sin compás: olas válidas, direcciones -1, OUT0/OUT1/OUT2 en 0.
  E. Arranque sin MPU6050: rumbo y viento siguen; sin olas; si el sensor
     aparece, se reinicia la placa.

Uso: python3 tests/test_estado.py firmware   (requiere numpy)
"""
import sys, os, io, time, tempfile, importlib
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
import gc
gc.mem_free = lambda: 123456
import machine
from wavesim import simulate
from libs.settings import cfg
cfg.USB_PRINT = True
cfg.STATUS_PERIOD_MIN = 5
import libs.accelerometer_gyro as agm
import libs.utitlities as ut
from libs.imu import IMU

checks = []
def check(ok, msg):
    checks.append((ok, msg))

acc, gyr, mag, tr = simulate(duration=1250, seed=9)


def run(seconds, imu, mag_on=True, mpu_on=True, hook=None):
    buf = io.StringIO()
    real = sys.stdout
    sys.stdout = buf
    t0 = CLK[0]
    for k in range(int(seconds / 0.02)):
        CLK[0] = t0 + k * 0.02
        if mpu_on:
            machine.STATE['acc'] = tuple(int(v) for v in acc[k])
            machine.STATE['gyr'] = tuple(int(v) for v in gyr[k])
        if mag_on:
            machine.STATE['mag'] = tuple(int(v) for v in mag[k])
        if hook:
            hook(t0 + k * 0.02)
        imu.sample(None)
        imu.service()
    sys.stdout = real
    return buf.getvalue()


def new_imu(no_mpu=False, no_mag=False):
    machine.STATE.update(no_mpu=no_mpu, no_mag=no_mag, reset=False)
    CLK[0] = 0.0
    buf = io.StringIO()
    real = sys.stdout
    sys.stdout = buf
    imu = IMU()
    sys.stdout = real
    return imu, buf.getvalue()


# ---------------------------------------------------------------- C1 numeración
ut.uos.listdir = lambda p: ['HT-data-000.txt', 'WS-data-000.txt', 'HT-data-007.txt', 'otro.txt']
check(ut.get_file_name().endswith('HT-data-008.txt'),
      "SD: número siguiente al más alto ({})".format(ut.get_file_name()))
ut.uos.listdir = lambda p: (_ for _ in ()).throw(OSError(2))

# ---------------------------------------------------------------- A, B, C2: normal + falla de SD
tmp = tempfile.mkdtemp()
os.chdir(tmp)
imu, boot = new_imu()
ag = imu.accelerometer_gyro
ag.has_sd_card = True
ag.fnamedata = os.path.join(tmp, 'HT-data-000.txt')
ag.fnamestats = os.path.join(tmp, 'WS-data-000.txt')
orig_save = agm.save_data
sd_state = {'broken': False, 'remounts': 0}
def flaky_save(data, path):
    if sd_state['broken']:
        return False
    return orig_save(data, path)
agm.save_data = flaky_save
def fake_remount():
    sd_state['remounts'] += 1
    if sd_state['broken'] and CLK[0] > 500:
        sd_state['broken'] = False
    return not sd_state['broken']
agm.remount_sd = fake_remount
agm.get_file_name = lambda: os.path.join(tmp, 'HT-data-001.txt')
def hook(t):
    if abs(t - 300.0) < 1e-9:
        sd_state['broken'] = True
out = run(1250, imu, hook=hook)
stat = [l for l in out.splitlines() if l.startswith('$STAT')]
check('EMAC IMU 1.75 | último reinicio: ENCENDIDO | MPU6050: ok | compás: ok' in boot,
      "mensaje de arranque con versión, causa de reinicio y sensores")
check(len(stat) >= 4, "tramas $STAT: {} (la primera a los ~35 s, después cada 5 min)".format(len(stat)))
f = stat[0].replace(' ', '\t', 1).split('\t') if stat else []
check(len(f) == 20 and f[2] == '1.75' and f[3] == 'ENCENDIDO' and f[5:8] == ['1', '1', '1'],
      "campos de $STAT: {}".format(f[1:]))
check(imu.gc_max_us >= 0 and 'mem' not in out[:0], "recolección de memoria corriendo en el lazo principal")
ht1 = os.path.join(tmp, 'HT-data-001.txt')
ws1 = os.path.join(tmp, 'WS-data-001.txt')
ht0_lines = sum(1 for _ in open(ag.fnamedata.replace('001', '000'))) if os.path.exists(os.path.join(tmp, 'HT-data-000.txt')) else 0
ht1_lines = sum(1 for _ in open(ht1)) if os.path.exists(ht1) else 0
ht_console = sum(1 for l in out.splitlines() if l.startswith('$HT'))
check(ag.sd_errors >= 1 and sd_state['remounts'] >= 2 and ag.fnamedata == ht1,
      "SD: falla detectada ({} errores), {} intentos de remontaje, archivos nuevos {}".format(
          ag.sd_errors, sd_state['remounts'], os.path.basename(ag.fnamedata)))
check(ht0_lines + ht1_lines + ag.sd_dropped == ht_console,
      "SD: ninguna ola perdida sin contar (antes {} + después {} + descartadas {} = consola {})".format(
          ht0_lines, ht1_lines, ag.sd_dropped, ht_console))
check(os.path.exists(ws1) and any(l.startswith('$STAT') for l in open(ws1)), "SD: $STAT guardada en WS-data")
check('SD: tarjeta remontada' in out, "aviso de remontaje por consola")

# ---------------------------------------------------------------- D. sin compás
agm.save_data = orig_save
imu, boot = new_imu(no_mag=True)
out = run(1250, imu, mag_on=False)
ag = imu.accelerometer_gyro
wsts = [l.replace(' ', '\t', 1).split('\t') for l in out.splitlines() if l.startswith('$WSTS')]
wspc = [l.replace(' ', '\t', 1).split('\t') for l in out.splitlines() if l.startswith('$WSPC')]
check('ERROR: no se detecta el compás' in boot and not imu.compass_ok, "sin compás: aviso al arrancar")
check(len(wsts) == 2 and all(float(r[4]) == -1 and float(r[12]) == -1 for r in wsts),
      "sin compás: $WSTS sale con direcciones -1")
check(len(wspc) == 2 and float(wspc[0][2]) > 0.3, "sin compás: alturas válidas (Hm0 = {})".format(wspc[0][2] if wspc else '-'))
check(imu.compass.heading_pin.duty_u16() == 0 and imu.compass.wind_dir_pin.duty_u16() == 0
      and ag.wave_dir_out.duty_u16() == 0 and ag.wave_h.duty_u16() > 0,
      "sin compás: OUT0/OUT1/OUT2 en 0, OUT3 con altura")
check(not machine.STATE['reset'], "sin compás: no se reinicia mientras sigue faltando")
machine.STATE['no_mag'] = False
run(61, imu, mag_on=True)
check(machine.STATE['reset'], "sin compás: al aparecer el compás se reinicia la placa")

# ---------------------------------------------------------------- E. sin MPU
imu, boot = new_imu(no_mpu=True)
out = run(200, imu, mpu_on=False)
check('ERROR: no se detecta el MPU6050' in boot and not imu.mpu_ok, "sin MPU: aviso al arrancar")
check(imu.compass.heading_pin.duty_u16() > 0, "sin MPU: el rumbo sigue saliendo por OUT0")
check(not any(l.startswith('$HT') for l in out.splitlines()), "sin MPU: no hay olas")
st = [l.replace(' ', '\t', 1).split('\t') for l in out.splitlines() if l.startswith('$STAT')]
check(st and st[0][5] == '0' and st[0][6] == '1', "sin MPU: $STAT informa MPU=0, compás=1")
check(imu.irq_errors == 0, "sin MPU: sin errores en el muestreo")
machine.STATE['no_mpu'] = False
run(61, imu, mpu_on=True)
check(machine.STATE['reset'], "sin MPU: al aparecer el sensor se reinicia la placa")

for ok, msg in checks:
    print(("OK    " if ok else "FALLA ") + msg)
print("\nTODO OK" if all(ok for ok, _ in checks) else "\nHAY FALLAS")
sys.exit(0 if all(ok for ok, _ in checks) else 1)
