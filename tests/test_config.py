"""Verifica que el firmware respeta config.py (corre en la PC, requiere numpy).
Copia el firmware a una carpeta temporal, cambia parámetros y corre una serie
simulada corta. Uso: python3 test_config.py <carpeta_1.7>"""
import sys, os, json, shutil, subprocess, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from wavesim import simulate
fw = os.path.abspath(sys.argv[1])
work = '/tmp/emac_cfg'
shutil.rmtree(work, ignore_errors=True); os.makedirs(work + '/cwd')
acc, gyr, mag, tr = simulate(duration=700, hs=0.8, tp=5.0, seed=5)
np.savez(work + '/s.npz', acc=acc, gyr=gyr, mag=mag)

def run(changes):
    d = work + '/fw'
    shutil.rmtree(d, ignore_errors=True)
    shutil.copytree(fw, d, ignore=shutil.ignore_patterns('tests', '__pycache__'))
    with open(d + '/config.py', 'a') as f:
        f.write('\n# --- cambios de prueba ---\n')
        for k, v in changes.items():
            f.write('{} = {!r}\n'.format(k, v))
    env = dict(os.environ, SIMCWD=work + '/cwd')
    p = subprocess.run([sys.executable, os.path.join(HERE, 'run_fw.py'), d, work + '/s.npz', work + '/o.json'],
                       env=env, capture_output=True, text=True)
    assert p.returncode == 0, p.stderr
    o = json.load(open(work + '/o.json'))
    if o['errors']:
        print('  ERRORES en el firmware:', o['errors'][:3])
        o['WSTS'] = []
    return o

ok = True
def check(name, cond):
    global ok
    print(('OK   ' if cond else 'FALLA'), name)
    ok = ok and cond

base = run({})
check('base: 1 período de 590 s en 700 s', len(base['WSTS']) == 1)
print('  (base: {} olas $HT)'.format(len(base['HT'])))
check('base: emite $HT, $WDIR y $WSPC', len(base['HT']) > 20 and len(base['WDIR']) == 1 and len(base['WSPC']) == 1)
o = run({'STATS_PERIOD_S': 290})
check('STATS_PERIOD_S = 290 -> 2 períodos', len(o['WSTS']) == 2)
o = run({'SEND_HT': False, 'SEND_WDIR': False})
check('SEND_HT/SEND_WDIR = False -> sin $HT ni $WDIR', len(o['HT']) == 0 and len(o['WDIR']) == 0 and len(o['WSTS']) == 1)
o = run({'WAVE_HEIGHT_CORR': 1.0})
r = o['WSTS'][0][1] / base['WSTS'][0][1]
import re
_c0 = float(re.search(r'^WAVE_HEIGHT_CORR\s*=\s*([0-9.]+)', open(os.path.join(fw, 'config.py'), encoding='utf-8').read(), re.M).group(1))
check('WAVE_HEIGHT_CORR {} -> 1.0 escala H1/3 por {:.3f}'.format(_c0, r), abs(r - 1 / _c0) < 0.03)
o = run({'HM0_CORR': 1.1})
r = o['WSPC'][0][1] / base['WSPC'][0][1]
check('HM0_CORR = 1.1 escala Hm0 por {:.3f}'.format(r), abs(r - 1.1) < 0.02)
o = run({'MAGDEC': 10.0})
d = (o['WDIR'][0][1] - base['WDIR'][0][1]) % 360
check('MAGDEC = 10 suma {:.1f}° a Dp'.format(d), abs(d - 10) < 0.5)
o = run({'TYPE_AN_OUT': 9, 'UART_BAUD': 1234})
check('valores inválidos -> se usan los por defecto sin colgarse', len(o['WSTS']) == 1)
o = run({'WIFI_ENABLE': True})
check('WIFI_ENABLE en placa sin radio -> sigue funcionando', len(o['WSTS']) == 1)
# UART en modo FULL (por defecto): salen todas las tramas
o = run({'UART_MODE': 'FULL'})
check('UART FULL: salen $HT y $WSTS por la UART', '$HT\t' in o['UART'] and '$WSTS\t' in o['UART'])
# UART en modo MESH: solo el aviso de encendido y una línea corta por período
o = run({'UART_MODE': 'MESH', 'MESH_ID': 'BOYA1', 'STATS_PERIOD_S': 290})
lines = [l for l in o['UART'].split('\n') if l]
print('  (MESH: {!r})'.format(lines))
check('UART MESH: sin tramas $ por la UART', '$' not in o['UART'])
check('UART MESH: solo 1 línea por período', len(lines) == 2
      and lines[0].startswith('BOYA1 #1 H1/3 ') and lines[1].startswith('BOYA1 #2 '))
check('UART MESH: cada línea < 200 bytes', all(len(l.encode()) < 200 for l in lines))
h = float(lines[0].split('H1/3 ')[1].split('m')[0])
check('UART MESH: H1/3 igual a $WSTS ({:.2f})'.format(h), abs(h - o['WSTS'][0][1]) < 0.006)
check('UART MESH: USB y estadísticos sin cambios', len(o['WSTS']) == 2 and len(o['HT']) > 20)
o = run({'UART_MODE': 'MESH', 'MESH_EVERY_N': 2, 'STATS_PERIOD_S': 290})
lines = [l for l in o['UART'].split('\n') if l]
check('MESH_EVERY_N = 2 -> 1 mensaje en 2 períodos', len(lines) == 1 and lines[0].startswith('EMAC01 #1 '))
o = run({'UART_MODE': 'LORA'})
check('UART_MODE inválido -> FULL', '$WSTS\t' in o['UART'])
print('\nTODO OK' if ok else '\nHAY FALLAS')
sys.exit(0 if ok else 1)
