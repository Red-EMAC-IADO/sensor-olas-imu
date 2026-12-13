# EMAC IMU 1.5 (beta IA)
# Basado en 1.4 (beta SD). Cambios principales:
#   - MPU6050: lectura en ráfaga (acelerómetro + temperatura + giróscopo en una
#     sola transacción I2C), escalas cacheadas y filtro pasa-bajos interno
#     (DLPF) activado para evitar aliasing de vibraciones a 50 Hz.
#   - Se usa el giróscopo (antes no se leía).
#   - La dirección de ola ya no se calcula con el máximo de velocidad horizontal
#     en ejes de la placa + moda, sino:
#       * por ola: covarianza entre velocidad vertical y aceleración horizontal
#         en ejes de Tierra (N/E) durante toda la ola;
#       * por período: análisis espectral cruzado (libs/wave_direction.py).
#   - Altura y período (cruce por cero, factor 1,20) quedan igual que en 1.4.
#   - La escritura de estadísticos ($WSTS / $WDIR, UART, SD) se hace en el lazo
#     principal (service()), no dentro de la interrupción del timer.

import machine  # type: ignore
from micropython import const  # type: ignore
from machine import I2C, Pin, PWM, UART  # type: ignore
from time import ticks_ms, ticks_diff
import math
from libs.utitlities import *
from libs.wave_direction import WaveDirection


#
def create_serial_uart(time_out=25, baud=9600, tx_pin=8, rx_pin=9) -> UART:
    return UART(1,
                baudrate=baud,
                timeout=time_out,  # type:ignore
                tx=Pin(tx_pin),
                rx=Pin(rx_pin))


#
def wave_dir_heading_correction(wd: float, hd: float) -> float:
    cwd = wd + hd
    return cwd % 360


def vec_dir_from(cN: float, cE: float, magdec: float) -> float:
    """Dirección DE DONDE VIENE la ola a partir del vector de covarianza
    (w * aN, w * aE), que apunta hacia donde se propaga."""
    return (math.degrees(math.atan2(cE, cN)) + 180.0 + magdec) % 360


#
def calc_mode(arr: list):
    if not arr:
        return 0
    frequencies = {}
    for num in arr:
        frequencies[num] = frequencies.get(num, 0) + 1
    mode = None
    max_frequency = 0
    for num, frequency in frequencies.items():
        if frequency > max_frequency:
            mode = num
            max_frequency = frequency
    return mode


class MPU6050:
    """MPU-6050 por I2C (versión optimizada para 1.5)."""

    ACC_LSB = (16384.0, 8192.0, 4096.0, 2048.0)
    GYR_LSB = (131.0, 65.5, 32.8, 16.4)

    def __init__(self, i2c: machine.I2C, address: int = 0x68):
        self.address = address
        self.i2c = i2c
        self.acc_scale = 1.0 / 16384.0
        self.gyr_scale = 1.0 / 131.0
        self.buf = bytearray(14)

    def wake(self) -> None:
        self.i2c.writeto_mem(self.address, 0x6B, bytes([0x01]))

    def sleep(self) -> None:
        self.i2c.writeto_mem(self.address, 0x6B, bytes([0x40]))

    def who_am_i(self) -> int:
        return self.i2c.readfrom_mem(self.address, 0x75, 1)[0]

    def write_accel_range(self, rng: int) -> None:
        self.i2c.writeto_mem(self.address, 0x1C, bytes([rng << 3]))
        self.acc_scale = 1.0 / self.ACC_LSB[rng]

    def write_gyro_range(self, rng: int) -> None:
        self.i2c.writeto_mem(self.address, 0x1B, bytes([rng << 3]))
        self.gyr_scale = 1.0 / self.GYR_LSB[rng]

    def write_lpf_range(self, rng: int) -> None:
        """DLPF 0..6: 0=260 Hz, 1=184, 2=94, 3=44, 4=21, 5=10, 6=5 Hz."""
        if rng < 0 or rng > 6:
            raise Exception("DLPF fuera de rango")
        self.i2c.writeto_mem(self.address, 0x1A, bytes([rng]))

    @staticmethod
    def _s16(h, l):
        v = (h << 8) | l
        return v - 65536 if v & 0x8000 else v

    def read_all(self):
        """Devuelve (ax, ay, az) en g y (gx, gy, gz) en grados/s."""
        b = self.buf
        self.i2c.readfrom_mem_into(self.address, 0x3B, b)
        s16 = self._s16
        sa, sg = self.acc_scale, self.gyr_scale
        return (s16(b[0], b[1]) * sa, s16(b[2], b[3]) * sa, s16(b[4], b[5]) * sa,
                s16(b[8], b[9]) * sg, s16(b[10], b[11]) * sg, s16(b[12], b[13]) * sg)

    def read_temperature(self) -> float:
        b = self.buf
        return self._s16(b[6], b[7]) / 340.0 + 36.53


class AccelerometerGyro():
    NWMAX = const(50)               # Max length for vectors
    NMAVG = const(10)               # Max length for Moving Average
    MIN_WAVE_HTH = 0.1              # Minimun Wave Heigth (mts)
    MAX_WAVE_HTH = 10.00            # Maximun Wave Heigth (mts)
    MIN_WAVE_PER = const(1000)      # Minimun Wave Period (millisec)
    MAX_WAVE_PER = const(40000)     # Maximun Wave Period (millisec)

    # 0 = AVG with STD;  1 = AVG of 1/3; 2 = AVG of 1/10
    TYPE_AN_OUT = const(1)

    # Fuente de la salida analógica de dirección (OUT2):
    # 0 = dirección de pico espectral Dp (si la calidad es buena; si no, 1/3)
    # 1 = dirección del tercio de olas más altas (por ola, covarianza)
    DIR_OUT_SOURCE = const(0)

    # Filtro pasa-bajos interno del MPU6050 (5 = 10 Hz). En 1.4 quedaba en
    # 0 (260 Hz) y con muestreo a 50 Hz las vibraciones se "doblaban" a la
    # banda de olas.
    MPU_DLPF = const(5)

    # Digital_High_Pass_Filter Config @ 20ms
    DHPF_COEF = 0.993
    DHPF_COEF_H = 0.993             # para las aceleraciones horizontales N/E

    # Rangos
    METERS_TO_BIN = 6553.5
    SECONDS_TO_BIN = 1310.7

    # Espera tras el arranque antes de alimentar el análisis espectral (ms):
    # da tiempo a que el AHRS converja con ganancias bajas.
    SPECTRAL_WARMUP_MS = const(60000)

    def __init__(self, i2c: I2C, Use_SERIALOUT=False, Sim_Mode=False, magdec=0.0) -> None:
        # Acelerometer
        address_accelerometer = i2c.scan()[0]
        self.accelerometer = MPU6050(i2c, address_accelerometer)
        self.accelerometer.wake()
        self.accelerometer.write_accel_range(0)
        self.accelerometer.write_gyro_range(0)
        self.accelerometer.write_lpf_range(self.MPU_DLPF)
        self.ax_off, self.ay_off, self.az_off = [-0.05, 0.02, 0.05]
        # Bias del giróscopo (°/s), se estima en los primeros 30 s
        self.gx_off, self.gy_off, self.gz_off = 0.0, 0.0, 0.0
        self.magdec = magdec

        # Outputs
        self.wave_dir_out = PWM(Pin(2), freq=50000, duty_u16=0)
        self.wave_h = PWM(Pin(3), freq=50000, duty_u16=0)
        self.wave_t = PWM(Pin(4), freq=50000, duty_u16=0)

        if Use_SERIALOUT:
            self.uart_1 = create_serial_uart()
            self.uart_1.write("EMAC IMU Sensor Ready (1.5 beta IA). \n")
            print(self.uart_1)
        else:
            self.uart_1 = None

        # Accelerometer Values
        self.lastmillis = ticks_ms()
        self.lastwrite = 0
        self.t_start = 0
        self.ai = 0
        self.ai0 = 0

        self.mvg_avg = [0 for _ in range(self.NMAVG)]
        self.iw = 0
        self.nw = 0
        self.PERIODS = [120, 290, 590, 1190, 1790]
        self.wp = 2  # Write To Terminal and DA each 9.5 min (590 sec)
        self.wp0 = 0
        self.dt = 0
        self.acc = [0, 0]
        self.vel = [0, 0]
        self.pos = [0, 0]
        self.acc_hpf = [0, 0]
        self.vel_hpf = [0, 0]
        self.pos_hpf = [0, 0]
        self.hs = [0 for _ in range(self.NWMAX)]
        self.ts = [0 for _ in range(self.NWMAX)]
        # Vector de covarianza por ola (hacia donde se propaga)
        self.wcn = [0.0 for _ in range(self.NWMAX)]
        self.wce = [0.0 for _ in range(self.NWMAX)]
        self.cov_n, self.cov_e = 0.0, 0.0
        # Horizontales N/E filtradas
        self.aN_last, self.aE_last = 0.0, 0.0
        self.aN_hpf, self.aE_hpf = 0.0, 0.0
        self.wave_dir_instantaneous = 0
        self.start_ZDC = True
        self.pmax = -10000
        self.pmin = 10000
        self.wheight = 0
        self.wperiod = 0
        self.heading = 0.0

        # Análisis espectral direccional
        self.wave_dir = WaveDirection(magdec)
        self.pending_stats = None

        self.simulate_mode = Sim_Mode
        self.debug_accelerometer = False
        self.debug_count = 0

        self.ax, self.ay, self.az, self.am, self._as = 0, 0, 0, 0, 0
        self.earth = (0.0, 0.0, 0.0, 0.0, 0.0)

        # SD Card Check
        self.has_sd_card = check_mount_sd()
        if self.has_sd_card:
            self.fnamedata = get_file_name()
            self.fnamestats = self.fnamedata.replace("HT-data", "WS-data")
            print("New Filename: ", self.fnamedata)

    ####
    def get_accel(self) -> tuple:
        """Lee acelerómetro y giróscopo en una sola transacción.
        Devuelve (ax, ay, az, am, as, gx, gy, gz) en ejes del sensor; a en g,
        giro en °/s con bias restado."""
        ax, ay, az, gx, gy, gz = self.accelerometer.read_all()
        ax += self.ax_off
        ay += self.ay_off
        az += self.az_off
        am = math.sqrt(ax * ax + ay * ay + az * az)
        _as = abs(ax) + abs(ay) + abs(az)
        return (ax, ay, az, am, _as,
                gx - self.gx_off, gy - self.gy_off, gz - self.gz_off)

    def set_gyro_bias(self, bx, by, bz):
        self.gx_off, self.gy_off, self.gz_off = bx, by, bz

    ####
    def sample(self, values, heading, earth):
        """values: tupla de get_accel(); heading: rumbo (°);
        earth: (up, aN, aE, sN, sE) en m/s2 y pendientes, ejes de Tierra."""
        self.ai0 = self.ai
        self.heading = heading
        self.earth = earth
        self.ax, self.ay, self.az, self.am, self._as = values[0], values[1], values[2], values[3], values[4]

        # Define by Board Orientation (igual que 1.4)
        self.az = -self.az
        self.ai = self.am if self.ay >= 0 else -self.am

        if self.simulate_mode:
            P = 10
            T = ticks_ms() / 1000
            A = 0.125
            self.ai = self.ai + A * math.sin(6.283 * T * (1 / P))

        # ---------------- Altura y período (sin cambios respecto de 1.4) ----
        self.ai = self.moving_average(self.mvg_avg, self.ai)
        self.acc_hpf[0] = self.acc_hpf[1]
        self.acc_hpf[1] = self.DHPF_COEF * (self.acc_hpf[1] + self.ai - self.ai0)

        self.dt = ticks_diff(ticks_ms(), self.lastmillis)
        self.lastmillis = ticks_ms()

        self.acc[0] = self.acc[1]
        self.acc[1] = self.acc_hpf[1] * 9.80665
        self.vel[0] = self.vel[1]
        self.vel[1] = self.vel[0] + (self.dt / 2000) * (self.acc[1] + self.acc[0])
        self.vel_hpf[0] = self.vel_hpf[1]
        self.vel_hpf[1] = self.DHPF_COEF * (self.vel_hpf[1] + self.vel[1] - self.vel[0])
        self.pos[0] = self.pos[1]
        self.pos[1] = self.pos[0] + (self.dt / 2000) * (self.vel_hpf[1] + self.vel_hpf[0])
        self.pos_hpf[0] = self.pos_hpf[1]
        self.pos_hpf[1] = self.DHPF_COEF * (self.pos_hpf[1] + self.pos[1] - self.pos[0])

        # ---------------- Dirección: horizontales en ejes de Tierra ---------
        up, aN, aE, sN, sE = earth
        self.aN_hpf = self.DHPF_COEF_H * (self.aN_hpf + aN - self.aN_last)
        self.aE_hpf = self.DHPF_COEF_H * (self.aE_hpf + aE - self.aE_last)
        self.aN_last, self.aE_last = aN, aE

        if not self.movement_calibration():
            # Covarianza w * a_h acumulada a lo largo de la ola
            w = self.vel_hpf[1]
            self.cov_n += w * self.aN_hpf
            self.cov_e += w * self.aE_hpf

            if ticks_ms() > self.SPECTRAL_WARMUP_MS:
                self.wave_dir.feed(up, aN, aE, sN, sE)

            if self.zero_down_cross(1.20):
                HTsts = "\t".join(["{:.0f}".format(self.lastmillis / 1000),
                                   str(self.nw),
                                   "{:.2f}".format(self.wheight),
                                   "{:.2f}".format(self.wperiod / 1000),
                                   "{:.0f}".format(self.wave_dir_instantaneous)
                                   ])
                print("$HT", HTsts)
                if self.uart_1 is not None:
                    self.uart_1.write('$HT\t')
                    self.uart_1.write(HTsts)
                    self.uart_1.write('\n')
                if self.has_sd_card:
                    save_data(data=HTsts, path=self.fnamedata)

        # Cierre del período de estadísticos: solo se toma una "foto" de los
        # datos; el cálculo y la escritura se hacen en service().
        self.wp0 = (ticks_diff(self.lastmillis, self.lastwrite) / 1000)
        if self.wp0 <= 0:
            self.wp0 = 0
        if self.wp0 >= self.PERIODS[self.wp]:
            n = min(self.nw, self.NWMAX)
            self.pending_stats = (ticks_ms(), n, self.hs[:n], self.ts[:n],
                                  self.wcn[:n], self.wce[:n], self.heading)
            self.reset_vectors()
            self.nw = 0
            self.lastwrite = self.lastmillis

        if self.debug_accelerometer:
            self.debug_count += 1
            if self.debug_count % 5 == 0:
                self.debug_count = 0
                self.acelerometer_raw_data()

    def movement_calibration(self) -> bool:
        if ticks_ms() < 30000:
            self.pos = [0, 0]
            self.vel = [0, 0]
            self.reset_vectors()
            self.start_ZDC = True
            self.lastmillis = ticks_ms()
            return True
        return False

    def reset_vectors(self):
        self.iw = 0
        self.nw = 0
        self.hs = [0 for _ in range(self.NWMAX)]
        self.ts = [0 for _ in range(self.NWMAX)]
        self.wcn = [0.0 for _ in range(self.NWMAX)]
        self.wce = [0.0 for _ in range(self.NWMAX)]

    # Zero Down Cross
    def zero_down_cross(self, WHCorr: float) -> bool:
        self.wheight = 0
        self.wperiod = 0
        self.pmax = max(self.pos_hpf[1], self.pmax)
        self.pmin = min(self.pos_hpf[1], self.pmin)

        if self.vel_hpf[0] <= 0 and self.vel_hpf[1] > 0:
            cn, ce = self.cov_n, self.cov_e
            self.cov_n, self.cov_e = 0.0, 0.0
            if self.start_ZDC:
                self.start_ZDC = False
                self.t_start = self.lastmillis
                self.pmax, self.pmin = -10000, 10000
            else:
                wheight = (self.pmax - self.pmin) * WHCorr
                wperiod = ticks_diff(self.lastmillis, self.t_start)
                self.pmax, self.pmin = -10000, 10000
                self.t_start = self.lastmillis

                if self.MIN_WAVE_HTH <= wheight <= self.MAX_WAVE_HTH and self.MIN_WAVE_PER <= wperiod <= self.MAX_WAVE_PER:
                    self.wheight = wheight
                    self.wperiod = wperiod
                    # Dirección de la ola (absoluta, de donde viene)
                    self.wave_dir_instantaneous = vec_dir_from(cn, ce, self.magdec)
                    # Buffer circular: se conservan las últimas NWMAX olas
                    i = self.iw
                    self.hs[i] = wheight
                    self.ts[i] = wperiod / 1000
                    self.wcn[i] = cn
                    self.wce[i] = ce
                    self.iw = (i + 1) % self.NWMAX
                    self.nw += 1
                    return True
        return False

    ####
    def service(self):
        """Llamar seguido desde el lazo principal: FFT pendientes y escritura
        de estadísticos."""
        self.wave_dir.process()
        if self.pending_stats is not None:
            st = self.pending_stats
            self.pending_stats = None
            self.write_data_waves(st)

    def write_data_waves(self, st):
        t_ms, n, hs, ts, wcn, wce, heading = st
        h13sd, t13sd, h13sh, t13sh = 0, 0, 0, 0
        h10sh, t10sh, hmax, tmax = 0, 0, 0, 0
        wdmode, wd10, wd13 = 0, 0, 0

        if n > self.NWMAX / 3:
            h13sd = self.get_mean_value_with_STD(hs)
            t13sd = self.get_mean_value_with_STD(ts)
            sectors = [int(vec_dir_from(wcn[i], wce[i], self.magdec) / 22.5) % 16 for i in range(n)]
            wdmode = calc_mode(sectors) * 22.5
            (h13sh, t13sh, wd13, h10sh, t10sh, wd10,
             hmax, tmax) = self.signif_height(hs, ts, wcn, wce, self.magdec)

        # Espectro direccional del período
        sp = self.wave_dir.finalize()

        WSTS = "\t".join(["{:.0f}".format(t_ms / 1000),
                          "{:.2f}".format(h13sh),
                          "{:.2f}".format(t13sh),
                          "{:.2f}".format(wd13),
                          "{:.2f}".format(h10sh),
                          "{:.2f}".format(t10sh),
                          "{:.2f}".format(wd10),
                          "{:.2f}".format(hmax),
                          "{:.2f}".format(tmax),
                          "{:.0f}".format(wdmode),
                          "{:.2f}".format(heading),
                          "{:.2f}".format(sp['Dp'])
                          ])
        WDIR = "\t".join(["{:.0f}".format(t_ms / 1000),
                          "{:.1f}".format(sp['Dp']),
                          "{:.1f}".format(sp['Dm']),
                          "{:.1f}".format(sp['spread']),
                          "{:.2f}".format(sp['r1']),
                          "{:.2f}".format(sp['K']),
                          "{:.2f}".format(sp['Hm0']),
                          "{:.2f}".format(sp['Tp']),
                          "{:.1f}".format(sp['Dp_slope']),
                          "{:.2f}".format(sp['r1_slope']),
                          str(sp['Q']),
                          str(sp['nseg']),
                          "{:.1f}".format(heading)
                          ])

        print("$WSTS\t", WSTS)
        print("$WDIR\t", WDIR)
        if self.uart_1 is not None:
            self.uart_1.write('$WSTS\t')
            self.uart_1.write(WSTS)
            self.uart_1.write('\n')
            self.uart_1.write('$WDIR\t')
            self.uart_1.write(WDIR)
            self.uart_1.write('\n')
        if self.has_sd_card:
            save_data(data="$WSTS\t" + WSTS, path=self.fnamestats)
            save_data(data="$WDIR\t" + WDIR, path=self.fnamestats)

        # Dirección para la salida analógica (ya es absoluta: NO se suma rumbo)
        if self.DIR_OUT_SOURCE == 0 and sp['Q'] == 0:
            wdir_out = sp['Dp']
        else:
            wdir_out = wd13

        if self.TYPE_AN_OUT == 0:
            hh, tt = h13sd, t13sd
        elif self.TYPE_AN_OUT == 2:
            hh, tt = h10sh, t10sh
        else:
            hh, tt = h13sh, t13sh
        self.wave_h.duty_u16(max(min(int(hh * self.METERS_TO_BIN), 65535), 0))
        self.wave_t.duty_u16(max(min(int(tt * self.SECONDS_TO_BIN), 65535), 0))
        self.wave_dir_out.duty_u16(max(min(int((wdir_out % 360) / 360 * 65535), 65535), 0))
        print("Heading:", heading, "Wave dir (abs):", wdir_out,
              "Dp:", sp['Dp'], "Q:", sp['Q'])

    @staticmethod
    def signif_height(hs, ts, wcn, wce, magdec):
        """H1/3, T1/3, H1/10, T1/10, Hmax, Tmax y direcciones de los tercios.
        La dirección de cada grupo es la suma vectorial de las covarianzas de
        sus olas (ponderación natural por energía), no una moda."""
        n = len(hs)
        idx = sorted(range(n), key=lambda i: -hs[i])
        n13 = max(1, round(n / 3))
        n10 = max(1, round(n / 10))

        def group(m):
            h = t = cn = ce = 0.0
            for i in idx[:m]:
                h += hs[i]
                t += ts[i]
                cn += wcn[i]
                ce += wce[i]
            return h / m, t / m, vec_dir_from(cn, ce, magdec)

        h13, t13, wd13 = group(n13)
        h10, t10, wd10 = group(n10)
        return h13, t13, wd13, h10, t10, wd10, hs[idx[0]], ts[idx[0]]

    @staticmethod
    def get_mean_value_with_STD(values: list) -> float:
        n = len(values)
        if n == 0:
            return 0
        avg = sum(values) / n
        add = 0
        for i in values:
            add += (i - avg) * (i - avg)
        std = math.sqrt(add / n)
        add = 0
        j = 0
        for i in values:
            if abs(i - avg) <= std:
                add += i
                j += 1
        return (add / j) if j > 0 else 0

    @staticmethod
    def moving_average(values: list, x: float) -> float:
        values.pop(0)
        values.append(x)
        return sum(values) / len(values)

    def acelerometer_raw_data(self):
        up, aN, aE, sN, sE = self.earth
        print("$RAW", ticks_ms(), self.dt,
              self.ax, self.ay, self.az,
              self.acc_hpf[1], self.vel_hpf[1], self.pos_hpf[1],
              "{:.3f}".format(up), "{:.3f}".format(aN), "{:.3f}".format(aE),
              sep="\t")

    def change_debug(self):
        self.debug_accelerometer = not self.debug_accelerometer
