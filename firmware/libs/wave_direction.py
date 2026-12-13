# EMAC IMU 1.6 (beta IA)  -  parámetros en config.py (sección 9)
# Dirección de olas por análisis espectral cruzado (método de boya direccional)
# y, desde 1.6, parámetros espectrales de altura y período:
#   Hm0 = 4 sqrt(m0)        altura significativa espectral
#   Tp  = 1 / f_pico        período de pico
#   Tm01 = m0 / m1          período medio
#   Tm02 = sqrt(m0 / m2)    período medio de cruce por cero (comparable a Tz)
#   Te  = Tm-10 = m-1 / m0  período energético
# con mn = integral de f^n E(f) df sobre la banda [flo, FMAX].
#
# Señales de entrada (a 50 Hz, ya en ejes de Tierra gracias al AHRS):
#   up  : aceleración vertical (m/s2, positiva hacia arriba)
#   aN  : aceleración horizontal Norte (m/s2)
#   aE  : aceleración horizontal Este (m/s2)
#   sN, sE : pendientes de la superficie (inclinación de la boya, adimensional)
#
# Procesamiento:
#   1) Diezmado 50 Hz -> 5 Hz por promedio de bloques de 10 (antialias simple).
#   2) Segmentos de NFFT = 256 muestras (51,2 s) con 50 % de solapamiento
#      (método de Welch), ventana de Hann, FFT radix-2.
#   3) Se acumulan auto-espectros y co/quad-espectros entre la vertical y cada
#      canal horizontal SOLO en la banda de olas (FMIN..FMAX) para ahorrar RAM.
#   4) Al cierre de cada período de estadísticos se calcula:
#        Hm0, Tp, dirección de pico Dp, dirección media Dm, dispersión
#        direccional, relación de chequeo y la misma dirección por el método
#        de pendientes (pitch-roll) para comparación.
#
# El trabajo pesado (FFT) se hace en el lazo principal con process(), no en la
# interrupción del timer. feed() es barato y se llama desde la interrupción.
#
# Direcciones: convención oceanográfica "DE DONDE VIENEN" las olas, 0-360,
# horario desde el norte magnético (+ declinación si se configura).

import math
from array import array

G = 9.80665


class FFT:
    """FFT compleja radix-2 in-place con tablas precalculadas."""

    def __init__(self, n):
        self.n = n
        bits = 0
        while (1 << bits) < n:
            bits += 1
        self.rev = array('H', [0] * n)
        for i in range(n):
            r, x = 0, i
            for _ in range(bits):
                r = (r << 1) | (x & 1)
                x >>= 1
            self.rev[i] = r
        self.cos = array('f', [math.cos(2 * math.pi * k / n) for k in range(n // 2)])
        self.sin = array('f', [-math.sin(2 * math.pi * k / n) for k in range(n // 2)])

    def run(self, re, im):
        n = self.n
        rev = self.rev
        for i in range(n):
            j = rev[i]
            if j > i:
                re[i], re[j] = re[j], re[i]
                im[i], im[j] = im[j], im[i]
        ct, st = self.cos, self.sin
        size = 2
        while size <= n:
            half = size >> 1
            step = n // size
            for start in range(0, n, size):
                k = 0
                for j in range(start, start + half):
                    wr = ct[k]
                    wi = st[k]
                    l = j + half
                    xr = re[l]
                    xi = im[l]
                    tr = wr * xr - wi * xi
                    ti = wr * xi + wi * xr
                    ur = re[j]
                    ui = im[j]
                    re[j] = ur + tr
                    im[j] = ui + ti
                    re[l] = ur - tr
                    im[l] = ui - ti
                    k += step
            size <<= 1


class WaveDirection:
    DEC = 10            # 50 Hz / 10 = 5 Hz
    FS_IN = 50.0
    NFFT = 256          # 51,2 s por segmento a 5 Hz
    FMIN = 0.05         # Hz (20 s)
    FMAX = 0.80         # Hz (1,25 s)
    NCH = 5             # up, aN, aE, sN, sE
    MIN_HM0 = 0.05      # m; por debajo la dirección se marca como no confiable
    MIN_R1 = 0.30       # concentración direccional mínima para dirección confiable
    # Parámetros espectrales de altura/período (1.6)
    # El límite inferior de integración se adapta al pico: flo = max(FMIN,
    # FLO_FACTOR * fp). Evita que el ruido de baja frecuencia (que la doble
    # integración amplifica como 1/f^4) infle Hm0 y los períodos.
    FLO_FACTOR = 0.5
    # Corrección hidrodinámica de la altura espectral (1.0 = ninguna). El
    # cruce por cero usa 1.20 porque parte del módulo de la aceleración; acá
    # se usa la aceleración vertical verdadera (AHRS), así que en principio
    # no hace falta. Ajustar solo con una referencia en campo.
    HM0_CORR = 1.0

    def __init__(self, magdec=0.0, cfg=None):
        self.magdec = magdec
        # 1.6: valores desde config.py (si se pasa cfg); si no, los de la clase
        if cfg is not None:
            self.FS_IN = 1000.0 / cfg.SAMPLE_INTERVAL_MS
            self.DEC = max(1, int(round(self.FS_IN / 5.0)))   # siempre ~5 Hz
            self.NFFT = cfg.SPEC_NFFT
            self.FMIN = cfg.SPEC_FMIN
            self.FMAX = cfg.SPEC_FMAX
            self.FLO_FACTOR = cfg.SPEC_FLO_FACTOR
            self.HM0_CORR = cfg.HM0_CORR
            self.MIN_HM0 = cfg.DIR_MIN_HM0
            self.MIN_R1 = cfg.DIR_MIN_R1
        self.fs = self.FS_IN / self.DEC
        n = self.NFFT
        self.df = self.fs / n
        self.k0 = max(1, int(math.ceil(self.FMIN / self.df)))
        self.k1 = min(n // 2 - 1, int(self.FMAX / self.df))
        self.nb = self.k1 - self.k0 + 1
        self.fft = FFT(n)
        self.win = array('f', [0.5 - 0.5 * math.cos(2 * math.pi * i / n) for i in range(n)])
        w2 = 0.0
        for v in self.win:
            w2 += v * v
        self.psd_scale = 2.0 / (self.fs * w2)
        # Factor por bin para pasar de aceleración a elevación:
        # 1 / ((2 pi f)^4 |H(f)|^2), con H la respuesta del diezmador (promedio
        # de DEC muestras), que atenúa algo las frecuencias altas.
        self.to_elev = array('f', [0.0] * self.nb)
        for b in range(self.nb):
            f = (self.k0 + b) * self.df
            w = 2 * math.pi * f
            x = math.pi * f / self.FS_IN
            h = math.sin(self.DEC * x) / (self.DEC * math.sin(x))
            self.to_elev[b] = 1.0 / (w * w * w * w * h * h)
        # Diezmador
        self.acc = [0.0] * self.NCH
        self.nacc = 0
        # Buffers circulares (5 Hz)
        self.buf = [array('f', [0.0] * n) for _ in range(self.NCH)]
        self.wi = 0
        self.filled = 0
        self.since_seg = 0
        # Segmento pendiente de procesar (copiado desde la interrupción)
        self.seg = [array('f', [0.0] * n) for _ in range(self.NCH)]
        self.seg_pending = False
        self.segs_dropped = 0
        # Trabajo de FFT
        self.re = array('f', [0.0] * n)
        self.im = array('f', [0.0] * n)
        self.reset_spectra()
        self.last = None

    def reset_spectra(self):
        nb = self.nb
        z = lambda: array('f', [0.0] * nb)
        # zz, NN, EE, Q(z,N), Q(z,E), C(z,N), C(z,E), C(N,E)
        self.Szz, self.SNN, self.SEE = z(), z(), z()
        self.QzN, self.QzE, self.CzN, self.CzE, self.CNE = z(), z(), z(), z(), z()
        # pendientes: sNsN, sEsE, Q(z,sN), Q(z,sE)
        self.SsN, self.SsE, self.QzsN, self.QzsE = z(), z(), z(), z()
        self.nseg = 0

    # ------------------------------------------------------------------
    # Llamar a 50 Hz desde la interrupción (barato)
    def feed(self, up, aN, aE, sN, sE):
        a = self.acc
        a[0] += up
        a[1] += aN
        a[2] += aE
        a[3] += sN
        a[4] += sE
        self.nacc += 1
        if self.nacc < self.DEC:
            return
        inv = 1.0 / self.nacc
        i = self.wi
        for c in range(self.NCH):
            self.buf[c][i] = a[c] * inv
            a[c] = 0.0
        self.nacc = 0
        self.wi = (i + 1) % self.NFFT
        if self.filled < self.NFFT:
            self.filled += 1
        self.since_seg += 1
        if self.filled == self.NFFT and self.since_seg >= self.NFFT // 2:
            self.since_seg = 0
            if self.seg_pending:
                self.segs_dropped += 1
                return
            # Copia linealizada (más antiguo primero)
            w = self.wi
            n = self.NFFT
            for c in range(self.NCH):
                src = self.buf[c]
                dst = self.seg[c]
                dst[0:n - w] = src[w:n]
                dst[n - w:n] = src[0:w]
            self.seg_pending = True

    def restart(self):
        """Descarta datos (p. ej. durante la estabilización inicial)."""
        self.acc = [0.0] * self.NCH
        self.nacc = 0
        self.wi = 0
        self.filled = 0
        self.since_seg = 0
        self.seg_pending = False
        self.reset_spectra()

    # ------------------------------------------------------------------
    def _load(self, x, y):
        """Carga dos canales reales (x + i y) con media removida y ventana."""
        n = self.NFFT
        w = self.win
        re, im = self.re, self.im
        mx = sum(x) / n
        my = sum(y) / n if y is not None else 0.0
        for i in range(n):
            re[i] = (x[i] - mx) * w[i]
            im[i] = (y[i] - my) * w[i] if y is not None else 0.0
        self.fft.run(re, im)

    def _split(self, k):
        """Separa X_k e Y_k de la FFT de x + i y."""
        n = self.NFFT
        re, im = self.re, self.im
        ar, ai = re[k], im[k]
        br, bi = re[n - k], -im[n - k]    # conj(C[n-k])
        xr, xi = 0.5 * (ar + br), 0.5 * (ai + bi)
        yr, yi = 0.5 * (ai - bi), -0.5 * (ar - br)
        return xr, xi, yr, yi

    # Llamar desde el lazo principal
    def process(self):
        if not self.seg_pending:
            return False
        s = self.seg
        nb, k0 = self.nb, self.k0
        Z = [0.0] * (2 * nb)
        N = [0.0] * (2 * nb)
        E = [0.0] * (2 * nb)
        SN = [0.0] * (2 * nb)
        SE = [0.0] * (2 * nb)
        # FFT 1: up + i*aN
        self._load(s[0], s[1])
        for b in range(nb):
            xr, xi, yr, yi = self._split(k0 + b)
            Z[2 * b], Z[2 * b + 1], N[2 * b], N[2 * b + 1] = xr, xi, yr, yi
        # FFT 2: aE + i*sN
        self._load(s[2], s[3])
        for b in range(nb):
            xr, xi, yr, yi = self._split(k0 + b)
            E[2 * b], E[2 * b + 1], SN[2 * b], SN[2 * b + 1] = xr, xi, yr, yi
        # FFT 3: sE
        self._load(s[4], None)
        for b in range(nb):
            k = k0 + b
            SE[2 * b], SE[2 * b + 1] = self.re[k], self.im[k]
        self.seg_pending = False   # ya se puede aceptar otro segmento
        for b in range(nb):
            zr, zi = Z[2 * b], Z[2 * b + 1]
            nr, ni = N[2 * b], N[2 * b + 1]
            er, ei = E[2 * b], E[2 * b + 1]
            pr, pi = SN[2 * b], SN[2 * b + 1]
            qr, qi = SE[2 * b], SE[2 * b + 1]
            self.Szz[b] += zr * zr + zi * zi
            self.SNN[b] += nr * nr + ni * ni
            self.SEE[b] += er * er + ei * ei
            # conj(Z) * X = (zr - i zi)(xr + i xi)
            self.CzN[b] += zr * nr + zi * ni
            self.QzN[b] += zr * ni - zi * nr
            self.CzE[b] += zr * er + zi * ei
            self.QzE[b] += zr * ei - zi * er
            self.CNE[b] += nr * er + ni * ei
            self.SsN[b] += pr * pr + pi * pi
            self.SsE[b] += qr * qr + qi * qi
            self.QzsN[b] += zr * pi - zi * pr
            self.QzsE[b] += zr * qi - zi * qr
        self.nseg += 1
        return True

    # ------------------------------------------------------------------
    def _dir(self, qn, qe, szz, shh, sign):
        """Dirección de procedencia y r1 a partir de los quad-espectros."""
        den = math.sqrt(szz * shh) if szz > 0 and shh > 0 else 0.0
        if den <= 0:
            return -1.0, 0.0
        a1 = sign * qn / den
        b1 = sign * qe / den
        r1 = math.sqrt(a1 * a1 + b1 * b1)
        prop = math.degrees(math.atan2(b1, a1))          # hacia dónde va
        frm = (prop + 180.0 + self.magdec) % 360.0        # de dónde viene
        return frm, (r1 if r1 < 1.0 else 1.0)

    def finalize(self):
        """Calcula los parámetros del período y reinicia acumuladores.
        Devuelve un dict (también queda en self.last)."""
        while self.seg_pending:
            self.process()
        nb, k0, df = self.nb, self.k0, self.df
        res = {'nseg': self.nseg, 'Hm0': 0.0, 'Tp': 0.0, 'Dp': -1.0, 'Dm': -1.0,
               'spread': -1.0, 'r1': 0.0, 'K': 0.0, 'Dp_slope': -1.0,
               'r1_slope': 0.0, 'Q': 9, 'dropped': self.segs_dropped,
               'Tm01': 0.0, 'Tm02': 0.0, 'Te': 0.0, 'm0': 0.0, 'flo': 0.0}
        if self.nseg == 0:
            self.last = res
            return res
        sc = self.psd_scale / self.nseg
        # Espectro de elevación E(f) = S_acc / ((2 pi f)^4 |H|^2)  [m2/Hz]
        Ef = [0.0] * nb
        for b in range(nb):
            Ef[b] = self.Szz[b] * sc * self.to_elev[b]
        # Pico con suavizado de 3 bins
        best, kp = -1.0, 0
        for b in range(nb):
            s = Ef[b]
            if b > 0:
                s += Ef[b - 1]
            if b < nb - 1:
                s += Ef[b + 1]
            if s > best:
                best, kp = s, b
        # Interpolación parabólica del pico
        fpk = (k0 + kp) * df
        if 0 < kp < nb - 1:
            y0, y1, y2 = Ef[kp - 1], Ef[kp], Ef[kp + 1]
            d = y0 - 2 * y1 + y2
            if d < 0 and y1 >= y0 and y1 >= y2:
                off = 0.5 * (y0 - y2) / d
                if -0.5 <= off <= 0.5:
                    fpk = (k0 + kp + off) * df
        res['Tp'] = 1.0 / fpk if fpk > 0 else 0.0

        # Momentos espectrales en la banda [flo, FMAX]
        flo = self.FMIN
        if self.FLO_FACTOR * fpk > flo:
            flo = self.FLO_FACTOR * fpk
        mm1 = m0 = m1 = m2 = 0.0
        for b in range(nb):
            f = (k0 + b) * df
            if f < flo:
                continue
            e = Ef[b] * df
            mm1 += e / f
            m0 += e
            m1 += e * f
            m2 += e * f * f
        c = self.HM0_CORR
        res['m0'] = m0 * c * c
        res['flo'] = flo
        if m0 > 0:
            res['Hm0'] = 4.0 * math.sqrt(m0) * c
            res['Te'] = mm1 / m0
            if m1 > 0:
                res['Tm01'] = m0 / m1
            if m2 > 0:
                res['Tm02'] = math.sqrt(m0 / m2)

        # Sumas en la banda de pico (kp-1..kp+1) y en toda la banda
        def bsum(arr, lo, hi):
            t = 0.0
            for i in range(lo, hi + 1):
                t += arr[i]
            return t
        lo, hi = max(0, kp - 1), min(nb - 1, kp + 1)
        szz = bsum(self.Szz, lo, hi)
        shh = bsum(self.SNN, lo, hi) + bsum(self.SEE, lo, hi)
        # Signo -1: con aceleraciones horizontales la quad-espectral z-x es
        # negativa en la dirección de propagación (ver README_1.5).
        dp, r1 = self._dir(bsum(self.QzN, lo, hi), bsum(self.QzE, lo, hi), szz, shh, -1.0)
        res['Dp'], res['r1'] = dp, r1
        res['spread'] = math.degrees(math.sqrt(2.0 * (1.0 - r1)))
        res['K'] = math.sqrt(shh / szz) if szz > 0 else 0.0
        # Dirección media (ponderada por energía de elevación en la banda)
        qn = qe = sz = sh = 0.0
        for b in range(nb):
            w = 2 * math.pi * (k0 + b) * df
            w4 = 1.0 / (w * w * w * w)
            qn += self.QzN[b] * w4
            qe += self.QzE[b] * w4
            sz += self.Szz[b] * w4
            sh += (self.SNN[b] + self.SEE[b]) * w4
        res['Dm'], _ = self._dir(qn, qe, sz, sh, -1.0)
        # Método de pendientes (pitch-roll): signo +1
        sss = bsum(self.SsN, lo, hi) + bsum(self.SsE, lo, hi)
        res['Dp_slope'], res['r1_slope'] = self._dir(bsum(self.QzsN, lo, hi),
                                                     bsum(self.QzsE, lo, hi), szz, sss, 1.0)
        # Calidad: 0 = ok, 1 = poca energía, 2 = baja concentración, 3 = pocos segmentos
        q = 0
        if self.nseg < 4:
            q = 3
        elif res['Hm0'] < self.MIN_HM0:
            q = 1
        elif r1 < self.MIN_R1:
            q = 2
        res['Q'] = q
        self.reset_spectra()
        self.segs_dropped = 0
        self.last = res
        return res
