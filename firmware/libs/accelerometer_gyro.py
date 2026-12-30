# EMAC IMU 1.75
# 1.6: parámetros en config.py; salidas centralizadas en emit() (USB, UART,
#      SD, Wi-Fi) habilitables por trama.
# 1.6: se agrega la trama $WSPC con altura y períodos espectrales (Hm0, Tp,
#      Tm01, Tm02, Te) junto a los de cruce por cero, y las opciones 3 y 4 de
#      TYPE_AN_OUT para sacarlos por las salidas analógicas.
# Basado en 1.5 / 1.4 (beta SD). Cambios principales de 1.5:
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
# Los parámetros ajustables se leen de config.py (libs/settings.py)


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
    # 1.6: todos los parámetros ajustables se leen de config.py (ver
    # libs/settings.py). Acá solo quedan valores derivados y de hardware.

    def __init__(self, i2c: I2C, cfg, wifi=None) -> None:
        self.cfg = cfg
        self.wifi = wifi
        self.NWMAX = cfg.WAVE_BUFFER
        self.NMAVG = cfg.MOVING_AVG_N
        self.MIN_WAVE_HTH = cfg.MIN_WAVE_HEIGHT_M
        self.MAX_WAVE_HTH = cfg.MAX_WAVE_HEIGHT_M
        self.MIN_WAVE_PER = int(cfg.MIN_WAVE_PERIOD_S * 1000)
        self.MAX_WAVE_PER = int(cfg.MAX_WAVE_PERIOD_S * 1000)
        self.WAVE_H_CORR = cfg.WAVE_HEIGHT_CORR
        self.MIN_WAVES = cfg.MIN_WAVES_FOR_STATS
        self.TYPE_AN_OUT = cfg.TYPE_AN_OUT
        self.DIR_OUT_SOURCE = cfg.DIR_OUT_SOURCE
        self.DHPF_COEF = cfg.DHPF_COEF
        self.DHPF_COEF_H = cfg.DHPF_COEF
        self.METERS_TO_BIN = 65535 / cfg.H_FULL_SCALE_M     # 6553,5 con 10 m
        self.SECONDS_TO_BIN = 65535 / cfg.T_FULL_SCALE_S    # 1310,7 con 50 s
        self.SETTLE_MS = int(cfg.STARTUP_SETTLE_S * 1000)
        # Eje vertical del sensor según ACC_MAP (fila ABAJO): da el signo de
        # la aceleración vertical para el cruce por cero y la dirección por ola.
        self.D_IDX, self.D_SGN = cfg.ACC_MAP[2]
        # Referencia de arranque: ticks_ms() NO vuelve a 0 con un soft reset
        # (Ctrl-D, Ejecutar en Thonny), así que los tiempos se miden desde acá.
        self.T_BOOT = ticks_ms()
        self.SPECTRAL_WARMUP_MS = int(cfg.SPEC_WARMUP_S * 1000)
        self.STATS_PERIOD_S = cfg.STATS_PERIOD_S

        # Acelerometer (1.7: si no está, se sigue sin medir olas)
        self.mpu_ok = False
        try:
            address_accelerometer = i2c.scan()[0]
            self.accelerometer = MPU6050(i2c, address_accelerometer)
            self.accelerometer.wake()
            self.accelerometer.write_accel_range(0)
            self.accelerometer.write_gyro_range(0)
            self.accelerometer.write_lpf_range(cfg.MPU_DLPF)
            self.mpu_ok = True
        except Exception as e:
            self.accelerometer = MPU6050(i2c, 0x68)
            print("ERROR: no se detecta el MPU6050 ({!r}). Sin medición de olas; "
                  "se reintenta cada 60 s.".format(e))
        self.ax_off, self.ay_off, self.az_off = cfg.ACC_OFFSET
        # Bias del giróscopo (°/s), se estima durante la estabilización
        self.gx_off, self.gy_off, self.gz_off = 0.0, 0.0, 0.0
        self.magdec = cfg.MAGDEC

        # Outputs
        self.wave_dir_out = PWM(Pin(2), freq=50000, duty_u16=0)
        self.wave_h = PWM(Pin(3), freq=50000, duty_u16=0)
        self.wave_t = PWM(Pin(4), freq=50000, duty_u16=0)

        # UART: 'FULL' = todas las tramas; 'MESH' = una línea corta por
        # período para un nodo LoRa Meshtastic (modo Serial TEXTMSG).
        self.uart_mesh = cfg.UART_ENABLE and cfg.UART_MODE == 'MESH'
        self.mesh_id = cfg.MESH_ID[:16]
        self.mesh_seq = 0      # número de mensaje (para detectar pérdidas)
        self.mesh_period = 0   # períodos desde el último mensaje
        if cfg.UART_ENABLE:
            self.uart_1 = create_serial_uart(baud=cfg.UART_BAUD)
            if not self.uart_mesh:   # en MESH solo salen los estadísticos
                self.uart_1.write("EMAC IMU Sensor Ready (1.75). \n")
            print(self.uart_1)
        else:
            self.uart_1 = None

        # Accelerometer Values
        self.lastmillis = ticks_ms()
        self.lastwrite = self.T_BOOT
        self.t_start = 0
        self.ai = 0
        self.ai0 = 0

        self.mvg_avg = [0 for _ in range(self.NMAVG)]
        self.iw = 0
        self.nw = 0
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

        # Análisis espectral (dirección, altura y períodos)
        self.wave_dir = WaveDirection(cfg.MAGDEC, cfg)
        self.pending_stats = None
        # 1.6: robustez. Las líneas para la SD se encolan (se pueden generar
        # dentro de la interrupción) y se escriben desde el lazo principal.
        self.sd_queue = []
        self.sd_dropped = 0
        # Muestras perdidas en el período (las cuenta imu.py) y descartes
        self.lost_samples = 0
        self.MAX_LOST_PCT = cfg.STATS_MAX_LOST_PCT
        self.EXPECTED = cfg.STATS_PERIOD_S * 1000 / cfg.SAMPLE_INTERVAL_MS
        self.stats_discarded = 0
        self.lost_total = 0
        # 1.7: direcciones válidas solo con compás; estado de la SD
        self.dir_valid = True
        self.sd_ok = True
        self.sd_errors = 0
        self.t_sd_retry = 0

        self.simulate_mode = cfg.SIM_MODE
        self.sim_a = 0.0
        self.debug_accelerometer = False
        self.debug_count = 0

        self.ax, self.ay, self.az, self.am, self._as = 0, 0, 0, 0, 0
        self.earth = (0.0, 0.0, 0.0, 0.0, 0.0)

        # SD Card Check
        self.has_sd_card = cfg.SD_ENABLE and check_mount_sd()
        if self.has_sd_card:
            self.fnamedata = get_file_name()
            self.fnamestats = self.fnamedata.replace("HT-data", "WS-data")
            print("New Filename: ", self.fnamedata)

    ####
    def emit(self, tag, text, sd_path=None):
        """Envía una trama a las salidas habilitadas en config.py:
        consola USB, UART, Wi-Fi y (si se indica el archivo) tarjeta SD."""
        if self.cfg.USB_PRINT:
            print(tag, text)
        if self.uart_1 is not None and not self.uart_mesh:
            self.uart_1.write(tag + '\t')
            self.uart_1.write(text)
            self.uart_1.write('\n')
        if self.wifi is not None:
            self.wifi.send(tag + '\t' + text)
        if sd_path is not None and self.has_sd_card:
            self._sd(sd_path, text if tag == "$HT" else tag + "\t" + text)

    def mesh_due(self):
        """True si en este período toca mandar el mensaje MESH."""
        if not self.uart_mesh or self.uart_1 is None:
            return False
        self.mesh_period += 1
        if self.mesh_period < self.cfg.MESH_EVERY_N:
            return False
        self.mesh_period = 0
        return True

    def mesh_send(self, text):
        """Una sola línea corta por la UART (el nodo Meshtastic la manda
        como un mensaje de texto; máximo ~200 bytes por mensaje)."""
        self.mesh_seq += 1
        line = "{} #{} {}".format(self.mesh_id, self.mesh_seq, text)[:200]
        try:
            self.uart_1.write(line + '\n')
        except Exception as e:
            print("# MESH: error de UART", repr(e))
        if self.cfg.USB_PRINT:
            print("$MESH", line)

    def _sd(self, path, line):
        """Encola una línea para la SD (no escribe: se llama desde la interrupción).
        Se guarda el tipo de archivo (0 = HT, 1 = WS) y no el nombre, porque el
        nombre puede cambiar si hay que remontar la tarjeta."""
        q = self.sd_queue
        if len(q) >= 200:
            q.pop(0)
            self.sd_dropped += 1
        q.append((0 if path == self.fnamedata else 1, line))

    def flush_sd(self):
        """Escribe en la SD lo encolado. Solo desde el lazo principal.
        1.7: si falla, las líneas vuelven a la cola y se reintenta remontar la
        tarjeta cada 60 s (con archivos nuevos)."""
        if not self.sd_queue:
            return
        if not self.sd_ok:
            if ticks_diff(ticks_ms(), self.t_sd_retry) < 60000:
                return
            self.t_sd_retry = ticks_ms()
            if not remount_sd():
                return
            self.fnamedata = get_file_name()
            self.fnamestats = self.fnamedata.replace("HT-data", "WS-data")
            self.sd_ok = True
            print("SD: tarjeta remontada. Archivos nuevos:", self.fnamedata, self.fnamestats)
        q = self.sd_queue
        self.sd_queue = []
        groups = ([], [])
        for kind, line in q:
            groups[kind].append(line)
        for kind in (0, 1):
            if not groups[kind]:
                continue
            path = self.fnamedata if kind == 0 else self.fnamestats
            if not save_data(data="\n".join(groups[kind]), path=path):
                self.sd_errors += 1
                self.sd_ok = False
                self.t_sd_retry = ticks_ms()
                pend = [(k2, l) for k2 in (0, 1) if k2 >= kind for l in groups[k2]]
                self.sd_queue = (pend + self.sd_queue)[-200:]
                print("SD: error de escritura; se reintenta montar la tarjeta cada 60 s.")
                return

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

    def reinit(self, i2c):
        """1.6: vuelve a configurar el MPU6050 después de recuperar el bus."""
        a = self.accelerometer
        a.i2c = i2c
        a.wake()
        a.write_accel_range(0)
        a.write_gyro_range(0)
        a.write_lpf_range(self.cfg.MPU_DLPF)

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

        # Signo vertical: en 1.4 era "ay >= 0" (placa con Y arriba). Ahora sale de
        # ACC_MAP: en reposo la fuerza específica sobre ABAJO es negativa.
        fD = values[self.D_IDX] * self.D_SGN
        self.az = -self.az
        self.ai = self.am if fD <= 0 else -self.am

        if self.simulate_mode:
            P = 10
            T = ticks_ms() / 1000
            A = 0.125
            self.sim_a = A * math.sin(6.283 * T * (1 / P))
            self.ai = self.ai + self.sim_a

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

            if ticks_diff(ticks_ms(), self.T_BOOT) > self.SPECTRAL_WARMUP_MS:
                # SIM_MODE: la misma onda simulada entra también al espectro
                # (Hm0, Tp, Tm01, Tm02, Te). Esperado: Hm0 ~ 8,8 m, Tp ~ 10 s.
                if self.simulate_mode:
                    up += self.sim_a * 9.80665
                self.wave_dir.feed(up, aN, aE, sN, sE)

            if self.zero_down_cross(self.WAVE_H_CORR):
                HTsts = "\t".join(["{:.0f}".format(self.lastmillis / 1000),
                                   str(self.nw),
                                   "{:.2f}".format(self.wheight),
                                   "{:.2f}".format(self.wperiod / 1000),
                                   "{:.0f}".format(self.wave_dir_instantaneous if self.dir_valid else -1)
                                   ])
                if self.cfg.SEND_HT:
                    self.emit("$HT", HTsts,
                              self.fnamedata if (self.has_sd_card and self.cfg.SD_LOG_HT) else None)
                elif self.has_sd_card and self.cfg.SD_LOG_HT:
                    self._sd(self.fnamedata, HTsts)

        # Cierre del período de estadísticos: solo se toma una "foto" de los
        # datos; el cálculo y la escritura se hacen en service().
        self.wp0 = (ticks_diff(self.lastmillis, self.lastwrite) / 1000)
        if self.wp0 <= 0:
            self.wp0 = 0
        if self.wp0 >= self.STATS_PERIOD_S:
            n = min(self.nw, self.NWMAX)
            self.pending_stats = (ticks_ms(), n, self.hs[:n], self.ts[:n],
                                  self.wcn[:n], self.wce[:n], self.heading,
                                  self.lost_samples)
            self.lost_total += self.lost_samples
            self.lost_samples = 0
            self.reset_vectors()
            self.nw = 0
            self.lastwrite = self.lastmillis

        if self.debug_accelerometer:
            self.debug_count += 1
            if self.debug_count % 5 == 0:
                self.debug_count = 0
                self.acelerometer_raw_data()

    def movement_calibration(self) -> bool:
        if ticks_diff(ticks_ms(), self.T_BOOT) < self.SETTLE_MS:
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
        self.flush_sd()

    def in_range(self, h, t):
        """Altura [m] y período [s] dentro de los límites de config.py."""
        return (self.MIN_WAVE_HTH <= h <= self.MAX_WAVE_HTH and
                self.MIN_WAVE_PER <= t * 1000 <= self.MAX_WAVE_PER)

    def write_data_waves(self, st):
        t_ms, n, hs, ts, wcn, wce, heading, lost = st
        h13sd, t13sd, h13sh, t13sh = 0, 0, 0, 0
        h10sh, t10sh, hmax, tmax = 0, 0, 0, 0
        wdmode, wd10, wd13 = 0, 0, 0

        if n >= self.MIN_WAVES:
            h13sd = self.get_mean_value_with_STD(hs)
            t13sd = self.get_mean_value_with_STD(ts)
            sectors = [int(vec_dir_from(wcn[i], wce[i], self.magdec) / 22.5) % 16 for i in range(n)]
            wdmode = calc_mode(sectors) * 22.5
            (h13sh, t13sh, wd13, h10sh, t10sh, wd10,
             hmax, tmax) = self.signif_height(hs, ts, wcn, wce, self.magdec)

        # Espectro direccional del período
        sp = self.wave_dir.finalize()

        # 1.6: período con muestras perdidas -> no se publica nada ni se
        # actualizan las salidas analógicas (quedan como estaban).
        lost_pct = 100.0 * lost / self.EXPECTED
        if lost > 0 and lost_pct > self.MAX_LOST_PCT:
            self.stats_discarded += 1
            print("# ESTADÍSTICO DESCARTADO t={:.0f} s: {} muestras perdidas ({:.1f} %, límite {} %)".format(
                t_ms / 1000, lost, lost_pct, self.MAX_LOST_PCT))
            return

        # Los estadísticos del período tienen que cumplir los mismos límites
        # que cada ola (MIN/MAX_WAVE_HEIGHT_M y MIN/MAX_WAVE_PERIOD_S). Si no,
        # no están bien determinados y se anulan todos: altura, período y
        # dirección en 0. Sin esto, en reposo salía el período de pico del
        # ruido del sensor. Q = 1 queda como diagnóstico.
        spec_ok = sp['Q'] != 3 and sp['Hm0'] > 0
        if not self.in_range(h13sh, t13sh):
            h13sd = t13sd = h13sh = t13sh = wd13 = 0
            h10sh = t10sh = wd10 = hmax = tmax = wdmode = 0
        if not (self.in_range(sp['Hm0'], sp['Tp']) and self.in_range(sp['Hm0'], sp['Tm02'])):
            for k in ('Hm0', 'Tp', 'Tm01', 'Tm02', 'Te', 'Dp', 'Dm', 'spread',
                      'r1', 'K', 'Dp_slope', 'r1_slope', 'flo'):
                sp[k] = 0.0
            if spec_ok:
                sp['Q'] = 1

        # 1.7: sin compás las direcciones no son válidas (quedan relativas a
        # la boya): se informan como -1 y OUT2 no se actualiza.
        if not self.dir_valid:
            wd13 = wd10 = wdmode = -1
            sp['Dp'] = sp['Dm'] = sp['Dp_slope'] = -1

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

        # Altura y períodos espectrales vs. cruce por cero (1.6)
        WSPC = "\t".join(["{:.0f}".format(t_ms / 1000),
                          "{:.2f}".format(sp['Hm0']),
                          "{:.2f}".format(sp['Tp']),
                          "{:.2f}".format(sp['Tm01']),
                          "{:.2f}".format(sp['Tm02']),
                          "{:.2f}".format(sp['Te']),
                          "{:.2f}".format(h13sh),
                          "{:.2f}".format(t13sh),
                          "{:.3f}".format(sp['flo']),
                          str(sp['Q']),
                          str(sp['nseg'])
                          ])

        sd = self.fnamestats if (self.has_sd_card and self.cfg.SD_LOG_STATS) else None
        if self.cfg.SEND_WSTS:
            self.emit("$WSTS", WSTS, sd)
        if self.cfg.SEND_WDIR:
            self.emit("$WDIR", WDIR, sd)
        if self.cfg.SEND_WSPC:
            self.emit("$WSPC", WSPC, sd)

        # Dirección para la salida analógica (ya es absoluta: NO se suma rumbo)
        if self.DIR_OUT_SOURCE == 0 and sp['Q'] == 0:
            wdir_out = sp['Dp']
        else:
            wdir_out = wd13

        if self.TYPE_AN_OUT == 3 and spec_ok:
            hh, tt = sp['Hm0'], sp['Tp']
        elif self.TYPE_AN_OUT == 4 and spec_ok:
            hh, tt = sp['Hm0'], sp['Tm02']
        elif self.TYPE_AN_OUT == 0:
            hh, tt = h13sd, t13sd
        elif self.TYPE_AN_OUT == 2:
            hh, tt = h10sh, t10sh
        else:
            hh, tt = h13sh, t13sh
        if not self.in_range(hh, tt):
            hh = tt = wdir_out = 0
        self.wave_h.duty_u16(max(min(int(hh * self.METERS_TO_BIN), 65535), 0))
        self.wave_t.duty_u16(max(min(int(tt * self.SECONDS_TO_BIN), 65535), 0))
        if self.dir_valid:
            self.wave_dir_out.duty_u16(max(min(int((wdir_out % 360) / 360 * 65535), 65535), 0))
        if self.mesh_due():
            self.mesh_send("H1/3 {:.2f}m Hmax {:.2f}m T1/3 {:.1f}s Tp {} Dir {}".format(
                h13sh, hmax, t13sh,
                "{:.1f}s".format(sp['Tp']) if spec_ok else "--",
                "{:.0f}".format(wdir_out % 360) if (self.dir_valid and wdir_out >= 0) else "--"))
        if self.cfg.USB_PRINT:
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
        if self.debug_accelerometer:
            print("# DA activado. 10 líneas por segundo:")
            print("# $RAW\tms\tdt_ms\tax\tay\taz\tacc_hpf\tvel_hpf\tpos_hpf\taUp\taN\taE")
            print("#     \t    \t     \t[g] ejes del sensor (az con signo de 1.4)\t[g]\t[m/s]\t[m]\t[m/s2] ejes de Tierra")
        else:
            print("# DA desactivado")
