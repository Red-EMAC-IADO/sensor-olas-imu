"""Valida la altura y los períodos espectrales de 1.6 contra los valores
verdaderos del mar simulado, y los compara con el cruce por cero.
Uso: python3 compare_hs.py <carpeta_1.7>"""
import sys, os, json, subprocess, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from wavesim import simulate
fw = sys.argv[1]
work = '/tmp/emac_sim_hs'; os.makedirs(work + '/cwd', exist_ok=True)
SC = [dict(name='chica_corta', hs=0.3, tp=3.0, seed=40),
      dict(name='media', hs=0.5, tp=4.0, seed=41),
      dict(name='base', hs=0.8, tp=5.0, seed=42),
      dict(name='mayor', hs=1.5, tp=8.0, seed=43),
      dict(name='mar_fondo', hs=2.5, tp=11.0, seed=44),
      dict(name='rolido_fuerte', hs=0.8, tp=5.0, roll_amp_deg=10.0, seed=45),
      dict(name='ruido_x3', hs=0.5, tp=4.0, acc_noise_g=0.009, seed=46),
      dict(name='gira_mucho', hs=0.8, tp=6.0, yaw_walk_deg=150.0, yaw_osc_deg=30.0, seed=47)]
rows = []
print('{:14s} | {:>5s} {:>5s} {:>5s} {:>5s} {:>5s} | {:>5s} {:>5s} {:>5s} {:>5s} {:>5s} | {:>5s} {:>5s}'.format(
    'escenario', 'Hm0', 'Tp', 'Tm01', 'Tm02', 'Te', 'Hm0', 'Tp', 'Tm01', 'Tm02', 'Te', 'H1/3', 'T1/3'))
print('{:14s} | {:^29s} | {:^29s} | {:^11s}'.format('', 'REAL (simulación)', '1.6 espectral', 'cruce cero'))
for sc in SC:
    p = dict(sc); name = p.pop('name')
    acc, gyr, mag, tr = simulate(duration=1300, **p)
    np.savez(work + '/s.npz', acc=acc, gyr=gyr, mag=mag)
    env = dict(os.environ, SIMCWD=work + '/cwd')
    subprocess.run([sys.executable, os.path.join(HERE, 'run_fw.py'), fw, work + '/s.npz', work + '/o.json'],
                   check=True, env=env, capture_output=True)
    o = json.load(open(work + '/o.json'))
    for w in o['WSPC']:
        r = dict(esc=name, Hm0_t=tr['Hm0'], Tp_t=tr['tp'], Tm01_t=tr['Tm01'], Tm02_t=tr['Tm02'], Te_t=tr['Te'],
                 Hm0=w[1], Tp=w[2], Tm01=w[3], Tm02=w[4], Te=w[5], H13=w[6], T13=w[7])
        rows.append(r)
        print('{:14s} | {:5.2f} {:5.2f} {:5.2f} {:5.2f} {:5.2f} | {:5.2f} {:5.2f} {:5.2f} {:5.2f} {:5.2f} | {:5.2f} {:5.2f}'.format(
            name, r['Hm0_t'], r['Tp_t'], r['Tm01_t'], r['Tm02_t'], r['Te_t'],
            r['Hm0'], r['Tp'], r['Tm01'], r['Tm02'], r['Te'], r['H13'], r['T13']), flush=True)
def err(k, kt):
    e = np.array([(r[k] - r[kt]) / r[kt] * 100 for r in rows])
    return np.mean(e), np.sqrt(np.mean(e ** 2))
print('\nError relativo % (sesgo medio / RMS):')
for k, kt, lab in (('Hm0', 'Hm0_t', 'Hm0 espectral'), ('Tp', 'Tp_t', 'Tp'), ('Tm01', 'Tm01_t', 'Tm01'),
                   ('Tm02', 'Tm02_t', 'Tm02'), ('Te', 'Te_t', 'Te'),
                   ('H13', 'Hm0_t', 'H1/3 cruce por cero vs Hm0'), ('T13', 'Tp_t', 'T1/3 cruce por cero vs Tp')):
    a, b = err(k, kt); print('  {:30s} {:+6.1f} / {:5.1f}'.format(lab, a, b))

# Control para las pruebas automáticas: Hm0 espectral dentro de ±6 % RMS
_, hm0_rms = err('Hm0', 'Hm0_t')
if not rows or hm0_rms > 6.0:
    print('\nFALLA: error RMS de Hm0 {:.1f} % (máximo 6 %)'.format(hm0_rms))
    sys.exit(1)
print('\nOK: error RMS de Hm0 {:.1f} %'.format(hm0_rms))
