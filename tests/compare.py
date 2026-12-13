"""Compara la dirección estimada por el firmware 1.4 y el 1.5 en varios
escenarios simulados. Uso: python3 compare.py <carpeta_1.4> <carpeta_1.5>"""
import sys, os, json, subprocess, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from wavesim import simulate
fw14, fw15 = sys.argv[1], sys.argv[2]
work = '/tmp/emac_sim'; os.makedirs(work + '/cwd', exist_ok=True)
rng = np.random.default_rng(7)
SC = []
for i in range(8):
    SC.append(dict(name='base%d' % i, dir_from=float(rng.integers(0, 360)), seed=10 + i))
SC += [dict(name='poca_pendiente', dir_from=200.0, follow_tilt=0.5, seed=30),
       dict(name='sin_pendiente', dir_from=45.0, follow_tilt=0.0, seed=31),
       dict(name='rolido_fuerte', dir_from=300.0, roll_amp_deg=10.0, seed=32),
       dict(name='gira_mucho', dir_from=90.0, yaw_walk_deg=150.0, yaw_osc_deg=30.0, seed=33),
       dict(name='ola_corta', dir_from=250.0, hs=0.4, tp=3.0, seed=34),
       dict(name='mar_abierto', dir_from=160.0, spread_s=4, hs=1.5, tp=8.0, seed=35)]
def cerr(a, b):
    return (a - b + 180) % 360 - 180
rows = []
CRASH = []
for sc in SC:
    p = dict(sc); name = p.pop('name')
    acc, gyr, mag, tr = simulate(duration=1300, **p)
    np.savez(work + '/s.npz', acc=acc, gyr=gyr, mag=mag)
    env = dict(os.environ, SIMCWD=work + '/cwd')
    for fw, tag in ((fw14, '14'), (fw15, '15')):
        subprocess.run([sys.executable, os.path.join(HERE, 'run_fw.py'), fw, work + '/s.npz',
                        work + '/o%s.json' % tag], check=True, env=env, capture_output=True)
    o14 = json.load(open(work + '/o14.json')); o15 = json.load(open(work + '/o15.json'))
    true = sc['dir_from']
    if o14['errors']:
        print('  ! 1.4 se colgó en', name, o14['errors'][:2]); CRASH.append(name)
    m14 = {round(w[0]): w for w in o14['WSTS']}
    for k in range(len(o15['WSTS'])):
        w15 = o15['WSTS'][k]; d15 = o15['WDIR'][k]
        w14 = m14.get(round(w15[0]))
        if w14 is None:
            w14 = [float('nan')] * 12
        r = dict(esc=name, real=true,
                 v14_out=(w14[3] + w14[10]) % 360, v14_moda=w14[11],
                 v15_Dp=d15[1], v15_Dm=d15[2], v15_wd13=w15[3], v15_slope=d15[8],
                 Hm0=d15[6], Tp=d15[7], r1=d15[4], K=d15[5], Q=d15[10])
        rows.append(r)
        print('{:15s} real {:5.0f} | 1.4 OUT2 {:5.0f} ({:+4.0f})  moda {:5.0f} ({:+4.0f}) | 1.5 Dp {:5.0f} ({:+4.0f}) Dm {:+4.0f} 1/3 {:+4.0f} pend {:+4.0f} | Hm0 {:.2f} Tp {:.1f} r1 {:.2f} K {:.2f} Q {:.0f}'.format(
            name, true, r['v14_out'], cerr(r['v14_out'], true), r['v14_moda'], cerr(r['v14_moda'], true),
            r['v15_Dp'], cerr(r['v15_Dp'], true), cerr(r['v15_Dm'], true), cerr(r['v15_wd13'], true),
            cerr(r['v15_slope'], true), r['Hm0'], r['Tp'], r['r1'], r['K'], r['Q']), flush=True)
def rms(key):
    e = np.array([cerr(r[key], r['real']) for r in rows])
    e = e[~np.isnan(e)]
    return np.sqrt(np.mean(e ** 2)), np.mean(np.abs(e))
print('\nError (RMS / medio absoluto) en grados:')
for k, lab in (('v14_out', '1.4 salida OUT2 (1/3 + rumbo)'), ('v14_moda', '1.4 moda absoluta'),
               ('v15_Dp', '1.5 Dp espectral (pico)'), ('v15_Dm', '1.5 Dm espectral (media)'),
               ('v15_wd13', '1.5 por ola, tercio mayor'), ('v15_slope', '1.5 Dp por pendientes')):
    a, b = rms(k); print('  {:32s} {:6.1f} / {:6.1f}'.format(lab, a, b))
print('Ventanas donde 1.4 tiró excepción (calc_mode vacío):', CRASH)
json.dump(rows, open(os.path.join(work, 'resultados.json'), 'w'), indent=1)
