"""
Simulador de oleaje direccional y de una boya con IMU (para PC, requiere numpy).

Genera las lecturas crudas que verían el MPU6050 y el QMC5883L montados en la
boya (mismos ejes y escalas que el hardware), para poder correr el firmware
1.4 y el 1.5 sin modificar y comparar la dirección de olas que estiman.

Modelo:
  - Mar lineal en aguas profundas, espectro JONSWAP, dispersión cos^2s.
  - La boya sigue el desplazamiento vertical y horizontal (orbital) y, con un
    factor 0..1, la pendiente de la superficie (boya "pitch-roll").
  - Perturbaciones: rolido/cabeceo propio de la boya (resonancia), giro lento
    de la boya alrededor del fondeo (yaw), inclinación media por corriente/
    viento, ruido y bias de sensores, tirones del fondeo.
"""
import numpy as np

G = 9.80665


def jonswap(f, hs, tp, gamma=3.3):
    fp = 1.0 / tp
    sig = np.where(f <= fp, 0.07, 0.09)
    r = np.exp(-((f - fp) ** 2) / (2 * sig ** 2 * fp ** 2))
    s = f ** -5 * np.exp(-1.25 * (fp / f) ** 4) * gamma ** r
    m0 = np.trapezoid(s, f)
    return s * (hs / 4) ** 2 / m0


def simulate(duration=1300.0, fs=50.0, hs=0.8, tp=5.0, dir_from=120.0, spread_s=10,
             follow_h=1.0, follow_tilt=1.0, roll_amp_deg=4.0, roll_f=0.9,
             mean_tilt_deg=5.0, yaw_walk_deg=40.0, yaw_osc_deg=15.0,
             snatch=0.05, acc_noise_g=0.003, gyro_noise_dps=0.05,
             gyro_bias_dps=1.5, mag_noise=15, incl_deg=-38.0, seed=1):
    rng = np.random.default_rng(seed)
    n = int(duration * fs)
    t = np.arange(n) / fs

    # --- Componentes de ola ---
    nf, nd = 120, 6
    f = np.linspace(0.05, 0.7, nf)
    df = f[1] - f[0]
    S = jonswap(f, hs, tp)
    to = np.radians((dir_from + 180.0) % 360)
    # muestreo de direcciones cos^2s alrededor de 'to'
    th = np.linspace(-np.pi, np.pi, 721)
    D = np.cos(th / 2) ** (2 * spread_s)
    cdf = np.cumsum(D); cdf /= cdf[-1]
    eta = np.zeros(n); xN = np.zeros(n); xE = np.zeros(n)
    sNt = np.zeros(n); sEt = np.zeros(n)
    for i in range(nf):
        w = 2 * np.pi * f[i]
        k = w * w / G
        for j in range(nd):
            a = np.sqrt(2 * S[i] * df / nd)
            dth = np.interp(rng.random(), cdf, th)
            d = to + dth
            ph = rng.random() * 2 * np.pi
            theta = ph - w * t                   # k.x - w t + ph, con x = 0
            eta += a * np.cos(theta)
            xi = -a * np.sin(theta)
            xN += xi * np.cos(d); xE += xi * np.sin(d)
            sl = -a * k * np.sin(theta)
            sNt += sl * np.cos(d); sEt += sl * np.sin(d)

    # Aceleraciones por diferencias (exactas para la suma de senos: usar -w^2
    # sería igual, pero así incluimos todo de forma consistente)
    def d2(x):
        return np.gradient(np.gradient(x, 1 / fs), 1 / fs)
    aU = d2(eta)
    aN = d2(xN) * follow_h
    aE = d2(xE) * follow_h

    # Tirones del fondeo: ruido horizontal de banda angosta ~0.3 Hz
    def narrow(fc, bw, amp):
        X = np.fft.rfft(rng.standard_normal(n))
        fr = np.fft.rfftfreq(n, 1 / fs)
        X *= np.exp(-((fr - fc) / bw) ** 2)
        x = np.fft.irfft(X, n)
        return x / (x.std() + 1e-12) * amp
    aN += narrow(0.3, 0.1, snatch)
    aE += narrow(0.3, 0.1, snatch)

    # --- Actitud ---
    rr = np.radians(roll_amp_deg)
    rollN = narrow(roll_f, 0.08, rr / np.sqrt(2))
    rollE = narrow(roll_f, 0.08, rr / np.sqrt(2))
    mt = np.radians(mean_tilt_deg)
    tiltN = -follow_tilt * sNt + rollN + mt * 0.6
    tiltE = -follow_tilt * sEt + rollE + mt * 0.8
    up = np.stack([tiltN, tiltE, np.ones(n)], 1)            # N, E, Up
    up /= np.linalg.norm(up, axis=1)[:, None]
    Db = np.stack([-up[:, 0], -up[:, 1], up[:, 2]], 1)      # Abajo del cuerpo en NED

    walk = np.cumsum(rng.standard_normal(n))
    walk = walk / (np.abs(walk).max() + 1e-9) * np.radians(yaw_walk_deg)
    psi = rng.random() * 2 * np.pi + walk + np.radians(yaw_osc_deg) * np.sin(2 * np.pi * t / 37.0)
    F0 = np.stack([np.cos(psi), np.sin(psi), np.zeros(n)], 1)
    F = F0 - (np.sum(F0 * Db, 1))[:, None] * Db
    F /= np.linalg.norm(F, axis=1)[:, None]
    Rt = np.cross(Db, F)
    R = np.stack([F, Rt, Db], 2)                             # columnas = ejes cuerpo en NED

    # Velocidad angular en cuerpo
    gyr = np.zeros((n, 3))
    dR = np.einsum('nji,njk->nik', R[:-1], R[1:])           # R_k^T R_{k+1}
    gyr[:-1, 0] = (dR[:, 2, 1] - dR[:, 1, 2]) / 2 * fs
    gyr[:-1, 1] = (dR[:, 0, 2] - dR[:, 2, 0]) / 2 * fs
    gyr[:-1, 2] = (dR[:, 1, 0] - dR[:, 0, 1]) / 2 * fs
    gyr[-1] = gyr[-2]

    # Fuerza específica en cuerpo (g)
    aNED = np.stack([aN, aE, -aU], 1)
    fE_ = aNED - np.array([0, 0, G])
    fb = np.einsum('nji,nj->ni', R, fE_) / G

    inc = np.radians(incl_deg)
    B = np.array([np.cos(inc), 0.0, np.sin(inc)]) * 0.23     # Gauss, NED
    mb = np.einsum('nji,j->ni', R, B)

    # --- A ejes y unidades de cada sensor ---
    # MPU (verificado en banco): F=-az, R=-ax, D=+ay  ->  ax=-R, ay=D, az=-F
    fb += rng.standard_normal(fb.shape) * acc_noise_g
    acc_off = np.array([-0.05, 0.02, 0.05])                  # lo que corrige el firmware
    acc_raw = np.stack([-fb[:, 1], fb[:, 2], -fb[:, 0]], 1) - acc_off
    gb = rng.uniform(-1, 1, 3) * gyro_bias_dps
    gd = np.degrees(gyr) + rng.standard_normal(gyr.shape) * gyro_noise_dps
    gyr_raw = np.stack([-gd[:, 1], gd[:, 2], -gd[:, 0]], 1) + gb
    # QMC: F=+mz, R=-mx, D=-my -> mx=-R, my=-D, mz=F
    mag_raw = np.stack([-mb[:, 1], -mb[:, 2], mb[:, 0]], 1) * 12000 + rng.standard_normal(mb.shape) * mag_noise

    acc_i = np.clip(np.round(acc_raw * 16384), -32768, 32767).astype(np.int16)
    gyr_i = np.clip(np.round(gyr_raw * 131), -32768, 32767).astype(np.int16)
    mag_i = np.clip(np.round(mag_raw), -32768, 32767).astype(np.int16)
    # Momentos espectrales "verdaderos" del mar simulado: se calculan sobre la
    # elevación realmente generada (las componentes de igual frecuencia
    # interfieren y la energía realizada no es exactamente la nominal).
    E_ = np.abs(np.fft.rfft(eta)) ** 2
    fr_ = np.fft.rfftfreq(n, 1 / fs)
    sel = (fr_ > 0.03) & (fr_ < 1.0)
    m = [np.sum(E_[sel] * fr_[sel] ** k) for k in (-1, 0, 1, 2)]
    m0_eta = np.var(eta)
    m = [v * m0_eta / m[1] for v in m]
    truth = dict(dir_from=dir_from, hs=hs, tp=tp,
                 Hm0=4 * np.sqrt(m[1]), Te=m[0] / m[1], Tm01=m[1] / m[2],
                 Tm02=np.sqrt(m[1] / m[3]),
                 heading_deg=(np.degrees(np.arctan2(R[:, 1, 0], R[:, 0, 0])) % 360))
    return acc_i, gyr_i, mag_i, truth
