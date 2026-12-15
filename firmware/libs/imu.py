# EMAC IMU 1.75
# Basado en 1.4 (beta SD). Cambios:
#   - 1.6: todos los parámetros ajustables se leen de config.py
#     (libs/settings.py). Acá quedan solo los pines, que son de hardware.
#   - 1.6: transmisión opcional por Wi-Fi (libs/wifi_link.py, Pico W).
#   - I2C a 400 kHz (lecturas más cortas dentro de la interrupción de 20 ms).
#   - Se lee el giróscopo y se estima la actitud con un AHRS (libs/ahrs.py).
#   - Las aceleraciones se llevan a ejes de Tierra (Arriba, Norte, Este) y se
#     entregan al cálculo de dirección de olas.
#   - El rumbo (heading) sale del AHRS: compensado por inclinación.
#   - service(): trabajo pesado (FFT, escritura de estadísticos, Wi-Fi) desde
#     el lazo principal.

from machine import Pin, I2C, PWM, Timer, ADC, WDT  # type: ignore
from time import sleep, ticks_ms, ticks_us, ticks_diff
import math
import json
import gc
import machine  # type: ignore
from libs.settings import cfg, show
from libs.accelerometer_gyro import AccelerometerGyro
from libs.compass import Compass
from libs.ahrs import Mahony
from libs.wifi_link import WifiLink
from libs.utitlities import *

G = 9.80665
DEG2RAD = math.pi / 180


class IMU:
    I2C_FREQ = 400000

    def __init__(self) -> None:
        self.cfg = cfg
        for w in cfg.warnings:
            print("CONFIG AVISO:", w)

        self.SAMPINTERVAL = cfg.SAMPLE_INTERVAL_MS
        self.MAGDEC = cfg.MAGDEC
        self.ACC_MAP = cfg.ACC_MAP
        self.MAG_MAP = cfg.MAG_MAP
        self.GYRO_CAL_MS = int(cfg.STARTUP_SETTLE_S * 1000)
        # ticks_ms() no vuelve a 0 con un soft reset: medir desde el arranque
        self.T_BOOT = ticks_ms()
        self.WIND_FS = cfg.WIND_ADC_FULL_SCALE
        self.WIND_OFF = cfg.WIND_OFFSET_DEG
        # Cada cuántas muestras se actualizan OUT0/OUT1 y se imprime $ORI
        self.HEAD_EVERY = max(1, int(round(cfg.HEADING_OUT_PERIOD_MS / self.SAMPINTERVAL)))
        self.ORI_EVERY = max(1, int(round(1000 / self.SAMPINTERVAL)))

        if cfg.WATCHDOG_ENABLE:
            self.watchdog = WDT(timeout=cfg.WATCHDOG_TIMEOUT_MS)

        # Wi-Fi (no hace nada si WIFI_ENABLE = False o la placa no tiene radio)
        self.wifi = WifiLink(cfg)

        i2c_accelerometer_gyro = I2C(1, sda=Pin(14), scl=Pin(15), freq=self.I2C_FREQ)
        self.accelerometer_gyro = AccelerometerGyro(i2c_accelerometer_gyro, cfg, self.wifi)

        i2c_compass = I2C(0, sda=Pin(16), scl=Pin(17), freq=self.I2C_FREQ)
        self.compass = Compass(i2c_compass, cfg)
        # 1.7: arranque degradado si falta un sensor
        self.mpu_ok = self.accelerometer_gyro.mpu_ok
        self.compass_ok = self.compass.ok
        self.accelerometer_gyro.dir_valid = self.compass_ok

        self.ahrs = Mahony(cfg)
        self.gyro_sum = [0.0, 0.0, 0.0]
        self.gyro_sq = [0.0, 0.0, 0.0]
        self.gyro_n = 0
        self.gyro_cal_done = False
        # 1.6: error de cero del giróscopo guardado en flash
        self.GB_SAVE = cfg.GYRO_BIAS_SAVE
        self.GB_STILL = cfg.GYRO_STILL_DPS
        self.GB_UPD_MS = int(cfg.GYRO_BIAS_UPDATE_MIN * 60000)
        self.gyro_bias = [0.0, 0.0, 0.0]     # °/s, ejes del sensor
        self.gyro_bias_src = "ninguno"
        self.gyro_bias_saved = None
        self.t_gb = 0
        if self.GB_SAVE:
            self.gyro_bias_saved = self._gb_load()
            if self.gyro_bias_saved is not None:
                self.gyro_bias = list(self.gyro_bias_saved)
                self.accelerometer_gyro.set_gyro_bias(*self.gyro_bias)
                print("Giróscopo: error de cero guardado {:.2f} {:.2f} {:.2f} °/s".format(*self.gyro_bias))
        self.heading = 0.0          # rumbo instantáneo del AHRS
        self.heading_out = None     # rumbo suavizado (HEADING_TAU_S) para salidas
        self.hc = 1.0
        self.hs = 0.0
        self.TAU = cfg.HEADING_TAU_S
        self.last_us = ticks_us()
        # Rechazo de glitches
        self.GF = cfg.GLITCH_FILTER
        self.G_ACC = cfg.GLITCH_ACC_G
        self.G_GYR = cfg.GLITCH_GYRO_DPS
        self.G_MAG = cfg.GLITCH_MAG_FRAC
        self.last_av = None
        self.last_cv = None
        self.rej_av = 0
        self.rej_cv = 0
        self.glitch_acc = 0
        self.glitch_mag = 0
        # 1.6: robustez
        self.wdt = getattr(self, 'watchdog', None)
        self.irq_alive = ticks_ms()        # última muestra completa sin error
        self.IRQ_ALIVE_MS = 3000           # sin muestras por más de esto: no se alimenta el watchdog
        self.irq_errors = 0
        self.irq_err_msg = ""
        self.irq_err_shown = 0
        self.t_msg = ticks_ms()
        self.i2c_err = [0, 0]              # errores seguidos: [MPU6050, compás]
        self.i2c_errors = 0
        self.i2c_recoveries = 0
        self.i2c_rec_shown = 0
        self.recover_msg = ""
        self.frozen = [0, 0]
        self.prev_raw = [None, None]
        self.last_good = [None, None]
        self.first_sample = True
        # 1.7: estado del equipo, memoria y sensores faltantes
        self.VERSION = "1.75"
        self.SEND_STAT = cfg.SEND_STAT
        self.STAT_MS = int(cfg.STATUS_PERIOD_MIN * 60000)
        self.t_stat = None
        self.max_us = 0
        self.overruns = 0
        self.t_gc = ticks_ms()
        self.gc_max_us = 0
        self.t_sensor_retry = ticks_ms()
        self.NO_MAG = (0.0, 0.0, 0.0, 0.0)
        self.reset_cause = self._reset_cause()
        print("EMAC IMU {} | último reinicio: {} | MPU6050: {} | compás: {} | SD: {}".format(
            self.VERSION, self.reset_cause, "ok" if self.mpu_ok else "NO",
            "ok" if self.compass_ok else "NO",
            "ok" if self.accelerometer_gyro.has_sd_card else "no"))

        self.wind_dir_input = ADC(28)

        self.led = Pin('LED', Pin.OUT, value=1)
        if cfg.STARTUP_TEST_S > 0:
            self.compass.heading_pin.duty_u16(65535)
            self.compass.wind_dir_pin.duty_u16(65535)
            self.accelerometer_gyro.wave_dir_out.duty_u16(65535)
            self.accelerometer_gyro.wave_h.duty_u16(65535)
            self.accelerometer_gyro.wave_t.duty_u16(65535)
            for _ in range(cfg.STARTUP_TEST_S):
                sleep(1)
                try:
                    self.watchdog.feed()
                except:
                    pass
        self.led.value(0)
        self.compass.heading_pin.duty_u16(0)
        self.compass.wind_dir_pin.duty_u16(0)
        self.accelerometer_gyro.wave_dir_out.duty_u16(0)
        self.accelerometer_gyro.wave_h.duty_u16(0)
        self.accelerometer_gyro.wave_t.duty_u16(0)

        self.write_counter = 0
        self.ori_counter = 0
        self.verbose_counter = 0
        self.debug_orientation = False
        self.bench = False
        self.bench_max = 0
        self.bench_sum = 0
        self.bench_n = 0

        self.timer = Timer()
        self.timer.init(mode=Timer.PERIODIC,
                        period=self.SAMPINTERVAL,
                        callback=self.sample)

    @staticmethod
    def _map(v, m):
        return (v[m[0][0]] * m[0][1], v[m[1][0]] * m[1][1], v[m[2][0]] * m[2][1])

    def sample(self, _):
        """Interrupción del timer (50 Hz). Un error en una muestra no corta el
        muestreo: se cuenta, la muestra se da por perdida y se sigue."""
        try:
            self._sample()
            self.irq_alive = ticks_ms()
        except Exception as e:
            self.irq_errors += 1
            self.irq_err_msg = repr(e)
            self.accelerometer_gyro.lost_samples += 1
            try:
                self.led.off()
            except Exception:
                pass

    def _read(self, k):
        """Lee el MPU6050 (k = 0) o el compás (k = 1) con recuperación del bus.
        Ante un error de I2C usa la última lectura buena (hasta 25 seguidas) y
        cuenta la muestra como perdida. A los 3, 10 y cada 50 errores seguidos,
        o si el sensor queda congelado, reinicia el bus y el sensor."""
        try:
            v = self.accelerometer_gyro.get_accel() if k == 0 else self.compass.get_compass()
        except Exception:
            self.i2c_errors += 1
            self.i2c_err[k] += 1
            n = self.i2c_err[k]
            if n == 3 or n == 10 or n % 50 == 0:
                self._i2c_recover(k)
            last = self.last_good[k]
            if last is None or n > 25:
                raise
            self.accelerometer_gyro.lost_samples += 1
            return last
        self.i2c_err[k] = 0
        # Sensor "congelado": devuelve exactamente lo mismo muestra tras muestra
        raw = (v[0], v[1], v[2], v[5], v[6], v[7]) if k == 0 else (v[0], v[1], v[2])
        if raw == self.prev_raw[k]:
            self.frozen[k] += 1
            if self.frozen[k] >= (50 if k == 0 else 100):
                self.frozen[k] = 0
                self._i2c_recover(k)
        else:
            self.frozen[k] = 0
            self.prev_raw[k] = raw
        self.last_good[k] = v
        return v

    def _i2c_recover(self, k):
        """Libera el bus I2C (9 pulsos de reloj + STOP) y reconfigura el sensor."""
        self.i2c_recoveries += 1
        bus, sda, scl = (1, 14, 15) if k == 0 else (0, 16, 17)
        name = "MPU6050" if k == 0 else "compás"
        try:
            from time import sleep_us
            ps = Pin(scl, Pin.OUT, value=1)
            pd = Pin(sda, Pin.IN, Pin.PULL_UP)
            for _ in range(9):
                ps.value(0)
                sleep_us(5)
                ps.value(1)
                sleep_us(5)
            pd = Pin(sda, Pin.OUT, value=0)
            sleep_us(5)
            ps.value(1)
            sleep_us(5)
            pd.value(1)
            i2c = I2C(bus, sda=Pin(sda), scl=Pin(scl), freq=self.I2C_FREQ)
            if k == 0:
                self.accelerometer_gyro.reinit(i2c)
            else:
                self.compass.reinit(i2c)
            self.recover_msg = name + " reiniciado"
        except Exception as e:
            self.recover_msg = "{}: no se pudo reiniciar ({!r})".format(name, e)

    @staticmethod
    def _reset_cause():
        try:
            rc = machine.reset_cause()
        except Exception:
            return "desconocido"
        for name, text in (("PWRON_RESET", "ENCENDIDO"), ("WDT_RESET", "WATCHDOG"),
                           ("HARD_RESET", "RESET"), ("SOFT_RESET", "SOFT")):
            if rc == getattr(machine, name, None):
                return text
        return str(rc)

    def _sample_compass_only(self):
        """1.7: sin MPU6050 solo se mantienen el rumbo (cálculo de 1.4) y el
        viento corregido. No hay olas ni estadísticos."""
        self.led.on()
        if self.compass_ok:
            wind_dir = ((self.wind_dir_input.read_u16() / self.WIND_FS) * 360 + self.WIND_OFF) % 360
            cv = self._read(1)
            cwd, degrees = self.compass.sample(cv, wind_dir, False, None)
            self.write_counter += 1
            if self.write_counter >= self.HEAD_EVERY:
                self.write_counter = 0
                self.compass.heading_pin.duty_u16(int((degrees / 360) * 65535))
                self.compass.wind_dir_pin.duty_u16(int((cwd / 360) * 65535))
        self.led.off()

    def _sample(self):
        if not self.mpu_ok:
            self._sample_compass_only()
            return
        t0 = ticks_us()
        self.led.on()

        av = self._read(0)     # (ax,ay,az,am,as,gx,gy,gz)
        cv = self._read(1) if self.compass_ok else self.NO_MAG     # (mx,my,mz,md)
        wind_dir = ((self.wind_dir_input.read_u16() / self.WIND_FS) * 360 + self.WIND_OFF) % 360

        now_us = ticks_us()
        dt = ticks_diff(now_us, self.last_us) / 1e6
        self.last_us = now_us
        # Huecos en el muestreo (interrupciones demoradas, CC, etc.)
        if self.first_sample:
            self.first_sample = False
        elif dt > 1.5 * self.SAMPINTERVAL / 1000:
            self.accelerometer_gyro.lost_samples += int(dt * 1000 / self.SAMPINTERVAL + 0.5) - 1
        if dt <= 0 or dt > 0.2:
            dt = self.SAMPINTERVAL / 1000

        if self.GF:
            av, cv = self._deglitch(av, cv)

        # Bias del giróscopo: promedio durante la estabilización (la boya
        # oscila alrededor de cero, el promedio de la rotación de olas es ~0)
        if not self.gyro_cal_done:
            if ticks_diff(ticks_ms(), self.T_BOOT) < self.GYRO_CAL_MS:
                for k in range(3):
                    v = av[5 + k]
                    self.gyro_sum[k] += v
                    self.gyro_sq[k] += v * v
                self.gyro_n += 1
            else:
                self._gyro_cal_end()
                self.gyro_cal_done = True
                self.ahrs.set_fast(False)

        # Ejes de la boya
        fF, fR, fD = self._map(av, self.ACC_MAP)
        g = (av[5] * DEG2RAD, av[6] * DEG2RAD, av[7] * DEG2RAD)
        gF, gR, gD = self._map(g, self.ACC_MAP)
        mF, mR, mD = self._map(cv, self.MAG_MAP)
        if not self.compass_ok:
            # Sin compás: campo ficticio fijo hacia el FRENTE. El AHRS queda
            # referido a la boya (rumbo 0): las alturas siguen siendo válidas.
            mF, mR, mD = 1.0, 0.0, 0.5

        self.ahrs.update(gF, gR, gD, fF, fR, fD, mF, mR, mD, dt)
        if self.GB_SAVE and self.GB_UPD_MS > 0 and self.gyro_cal_done and \
                ticks_diff(ticks_ms(), self.t_gb) >= self.GB_UPD_MS:
            self._gyro_bias_update()

        # Aceleración en ejes de Tierra (fuerza específica + gravedad)
        eN, eE, eD = self.ahrs.to_earth(fF, fR, fD)
        up = -(eD + 1.0) * G
        aN = eN * G
        aE = eE * G
        sN, sE = self.ahrs.slopes()
        yaw = math.atan2(self.ahrs.R[1][0], self.ahrs.R[0][0]) * 57.29578
        self.heading = (yaw + self.MAGDEC) % 360
        # Rumbo de salida suavizado (pasa-bajos sobre el vector unitario)
        hr = self.heading * DEG2RAD
        if self.heading_out is None or self.TAU <= 0:
            self.hc, self.hs = math.cos(hr), math.sin(hr)
        else:
            k = dt / (self.TAU + dt)
            self.hc += k * (math.cos(hr) - self.hc)
            self.hs += k * (math.sin(hr) - self.hs)
        self.heading_out = math.atan2(self.hs, self.hc) * 57.29578 % 360

        verbose = False
        self.verbose_counter += 1
        if self.verbose_counter >= 10:
            self.verbose_counter = 0
            verbose = True

        cwd, degrees = self.compass.sample(cv, wind_dir, verbose,
                                           self.heading_out if self.cfg.HEADING_FROM_AHRS else None)
        self.accelerometer_gyro.sample(av, degrees, (up, aN, aE, sN, sE))

        if self.debug_orientation:
            self.ori_counter += 1
            if self.ori_counter >= self.ORI_EVERY:
                self.ori_counter = 0
                y, p, r = self.ahrs.euler_deg()
                print("$ORI\t{:.1f}\t{:.1f}\t{:.1f}\t{:.1f}\t{:.1f}\t{:.3f}\t{:.3f}\t{:.3f}\t{}".format(
                    (y + self.MAGDEC) % 360, self.heading_out, p, r, self.ahrs.tilt_deg(),
                    up, aN, aE, self.glitch_acc + self.glitch_mag))

        self.write_counter += 1
        if self.write_counter >= self.HEAD_EVERY:
            self.write_counter = 0
            if self.compass_ok:
                self.compass.heading_pin.duty_u16(int((degrees / 360) * 65535))
                self.compass.wind_dir_pin.duty_u16(int((cwd / 360) * 65535))

        self.led.off()
        el = ticks_diff(ticks_us(), t0)
        if el > self.max_us:
            self.max_us = el
        if el > self.SAMPINTERVAL * 1000:
            self.overruns += 1
        if self.bench:
            self.bench_sum += el
            self.bench_n += 1
            if el > self.bench_max:
                self.bench_max = el

    def service(self):
        """Llamar desde el lazo principal."""
        self.accelerometer_gyro.service()
        self.wifi.service()
        now = ticks_ms()
        # Watchdog: se alimenta desde el lazo principal y solo si la
        # interrupción de muestreo sigue funcionando. Si se cuelga el lazo
        # principal o el muestreo, la placa se reinicia.
        if self.wdt is not None and ticks_diff(now, self.irq_alive) < self.IRQ_ALIVE_MS:
            self.wdt.feed()
        # 1.7: recolección de memoria controlada, una vez por segundo y en el
        # lazo principal (cortas y previsibles, en vez de largas y al azar).
        if ticks_diff(now, self.t_gc) >= 1000:
            self.t_gc = now
            t = ticks_us()
            gc.collect()
            d = ticks_diff(ticks_us(), t)
            if d > self.gc_max_us:
                self.gc_max_us = d
        # 1.7: trama de estado
        if self.SEND_STAT:
            if self.t_stat is None:
                due = ticks_diff(now, self.T_BOOT) >= self.GYRO_CAL_MS + 5000
            else:
                due = ticks_diff(now, self.t_stat) >= self.STAT_MS
            if due:
                self.t_stat = now
                self._emit_status()
        # 1.7: si falta un sensor, se lo busca cada 60 s; si aparece, se
        # reinicia la placa para arrancar limpio (salidas en 0, calibraciones).
        if (not self.mpu_ok or not self.compass_ok) and ticks_diff(now, self.t_sensor_retry) >= 60000:
            self.t_sensor_retry = now
            if self._missing_sensor_found():
                print("Sensor detectado: se reinicia la placa.")
                machine.reset()
        # Avisos (como mucho uno cada 10 s)
        if ticks_diff(now, self.t_msg) > 10000:
            if self.irq_errors != self.irq_err_shown:
                print("AVISO muestreo: {} errores en total (último: {})".format(
                    self.irq_errors, self.irq_err_msg))
                self.irq_err_shown = self.irq_errors
                self.t_msg = now
            if self.i2c_recoveries != self.i2c_rec_shown:
                print("AVISO I2C: {} recuperaciones, {} errores de lectura (último: {})".format(
                    self.i2c_recoveries, self.i2c_errors, self.recover_msg))
                self.i2c_rec_shown = self.i2c_recoveries
                self.t_msg = now
        if self.bench and self.bench_n >= 500:
            print("$BENCH\t{}\t{}\t{}\t{}".format(self.bench_sum // self.bench_n, self.bench_max,
                                                    self.glitch_acc, self.glitch_mag))
            self.bench_sum, self.bench_n, self.bench_max = 0, 0, 0

    ####
    def compass_calibration(self):
        self.timer.deinit()
        wdt = getattr(self, 'watchdog', None)
        self.compass.calibration(wdt.feed if wdt is not None else None)
        self.timer = Timer()
        self.timer.init(mode=Timer.PERIODIC,
                        period=self.SAMPINTERVAL,
                        callback=self.sample)

    def _deglitch(self, av, cv):
        """Descarta muestras que saltan más de lo físicamente posible."""
        la = self.last_av
        if la is not None:
            G = self.G_ACC
            W = self.G_GYR
            if (abs(av[0] - la[0]) > G or abs(av[1] - la[1]) > G or abs(av[2] - la[2]) > G or
                    abs(av[5] - la[5]) > W or abs(av[6] - la[6]) > W or abs(av[7] - la[7]) > W):
                self.rej_av += 1
                if self.rej_av < 3:
                    self.glitch_acc += 1
                    av = la
                else:
                    self.rej_av = 0
            else:
                self.rej_av = 0
        self.last_av = av
        lc = self.last_cv
        if lc is not None:
            lim = self.G_MAG * lc[3]
            if abs(cv[0] - lc[0]) > lim or abs(cv[1] - lc[1]) > lim or abs(cv[2] - lc[2]) > lim:
                self.rej_cv += 1
                if self.rej_cv < 3:
                    self.glitch_mag += 1
                    cv = lc
                else:
                    self.rej_cv = 0
            else:
                self.rej_cv = 0
        self.last_cv = cv
        return av, cv

    def _missing_sensor_found(self):
        for ok, bus, sda, scl in ((self.mpu_ok, 1, 14, 15), (self.compass_ok, 0, 16, 17)):
            if ok:
                continue
            try:
                if I2C(bus, sda=Pin(sda), scl=Pin(scl), freq=self.I2C_FREQ).scan():
                    return True
            except Exception:
                pass
        return False

    def _status_line(self):
        ag = self.accelerometer_gyro
        try:
            temp = "{:.1f}".format(ag.accelerometer.read_temperature()) if self.mpu_ok else "-1"
        except Exception:
            temp = "-1"
        return "\t".join([
            "{:.0f}".format(ticks_ms() / 1000),
            self.VERSION,
            self.reset_cause,
            "{:.0f}".format(ticks_diff(ticks_ms(), self.T_BOOT) / 1000),
            "1" if self.mpu_ok else "0",
            "1" if self.compass_ok else "0",
            "1" if (ag.has_sd_card and ag.sd_ok) else "0",
            str(self.irq_errors),
            str(self.i2c_errors),
            str(self.i2c_recoveries),
            str(ag.lost_total + ag.lost_samples),
            str(ag.stats_discarded),
            str(ag.sd_errors),
            str(ag.sd_dropped),
            str(getattr(gc, 'mem_free', lambda: -1)()),
            str(self.max_us),
            str(self.overruns),
            str(self.gc_max_us),
            temp])

    def _emit_status(self):
        ag = self.accelerometer_gyro
        sd = ag.fnamestats if (ag.has_sd_card and self.cfg.SD_LOG_STATS) else None
        ag.emit("$STAT", self._status_line(), sd)
        self.max_us = 0
        self.gc_max_us = 0

    def change_orientation_debug(self):
        self.debug_orientation = not self.debug_orientation
        if self.debug_orientation:
            print("# DO activado. Una línea por segundo:")
            print("# $ORI\trumbo_AHRS\trumbo_salida\tcabeceo\trolido\tinclinacion\taUp\taN\taE\tglitches")
            print("#     \t[°]       \t[°] suav.  \t[°]    \t[°]   \t[°]        \t[m/s2] (sin gravedad)\t[cant.]")
        else:
            print("# DO desactivado")

    def change_bench(self):
        self.bench = not self.bench
        self.bench_sum, self.bench_n, self.bench_max = 0, 0, 0
        if self.bench:
            print("# BT activado. Una línea cada 500 muestras (10 s):")
            print("# $BENCH\tprom_us\tmax_us\tglitch_acc\tglitch_compas")
            print("#   tiempo de cada muestreo; tiene que quedar bien por debajo de", self.SAMPINTERVAL * 1000, "us")
        else:
            print("# BT desactivado")

    # ------------------------------------------------------------------
    # Error de cero del giróscopo (1.6)
    def _gb_load(self):
        try:
            with open('gyro_bias.json') as f:
                d = json.load(f)
            b = [float(x) for x in d['bias_dps']]
            if len(b) == 3 and max(abs(x) for x in b) < 30:
                return b
        except Exception:
            pass
        return None

    def _gb_save(self):
        try:
            with open('gyro_bias.json', 'w') as f:
                json.dump({'bias_dps': [round(x, 4) for x in self.gyro_bias]}, f)
            self.gyro_bias_saved = list(self.gyro_bias)
        except Exception as e:
            print("Giróscopo: no se pudo guardar gyro_bias.json:", e)

    def _gyro_cal_end(self):
        """Fin de la estabilización: decide qué error de cero usar."""
        n = self.gyro_n
        self.t_gb = ticks_ms()
        if n < 10:
            return
        mean = [self.gyro_sum[k] / n for k in range(3)]
        std = max(math.sqrt(max(0.0, self.gyro_sq[k] / n - mean[k] * mean[k])) for k in range(3))
        # av ya viene con el valor cargado restado: el total es cargado + promedio
        meas = [self.gyro_bias[k] + mean[k] for k in range(3)]
        if self.GB_SAVE and self.gyro_bias_saved is not None and std > self.GB_STILL:
            self.gyro_bias_src = "guardado (arranque movido, desvío {:.1f} °/s)".format(std)
        else:
            self.gyro_bias = meas
            self.accelerometer_gyro.set_gyro_bias(*meas)
            self.gyro_bias_src = "medido al arrancar (desvío {:.1f} °/s)".format(std)
            if self.GB_SAVE and std <= self.GB_STILL:
                self._gb_save()
        print("Giróscopo: error de cero {:.2f} {:.2f} {:.2f} °/s, {}".format(
            self.gyro_bias[0], self.gyro_bias[1], self.gyro_bias[2], self.gyro_bias_src))

    def _gyro_bias_update(self):
        """Pasa al error de cero lo que estimó el término integral del AHRS."""
        self.t_gb = ticks_ms()
        a = self.ahrs
        ib = (a.ibx, a.iby, a.ibz)                   # rad/s, ejes de la boya
        s = [0.0, 0.0, 0.0]
        for k in range(3):
            idx, sgn = self.ACC_MAP[k]
            s[idx] = ib[k] * sgn / DEG2RAD           # °/s, ejes del sensor
        nb = [self.gyro_bias[k] - s[k] for k in range(3)]
        if max(abs(x) for x in nb) > 30:
            return
        self.gyro_bias = nb
        self.accelerometer_gyro.set_gyro_bias(*nb)
        a.ibx, a.iby, a.ibz = 0.0, 0.0, 0.0
        self.gyro_bias_src = "actualizado en operación"
        old = self.gyro_bias_saved
        if old is None or max(abs(nb[k] - old[k]) for k in range(3)) > 0.05:
            self._gb_save()

    def show_config(self):
        show(self.cfg)
        print("EMAC IMU {} | último reinicio: {} | MPU6050: {} | compás: {} | memoria libre: {} bytes".format(
            self.VERSION, self.reset_cause, "ok" if self.mpu_ok else "NO",
            "ok" if self.compass_ok else "NO", getattr(gc, "mem_free", lambda: -1)()))
        print("Giróscopo: error de cero {:.2f} {:.2f} {:.2f} °/s ({})".format(
            self.gyro_bias[0], self.gyro_bias[1], self.gyro_bias[2], self.gyro_bias_src))
        print(self.wifi.status())
        print("Muestras descartadas por glitch: acelerómetro/giróscopo {}, compás {}".format(
            self.glitch_acc, self.glitch_mag))
        ag = self.accelerometer_gyro
        print("Robustez: errores de muestreo {}, errores I2C {}, recuperaciones I2C {}, "
              "líneas SD perdidas {}, estadísticos descartados {}, muestras perdidas en el período {}".format(
                  self.irq_errors, self.i2c_errors, self.i2c_recoveries,
                  ag.sd_dropped, ag.stats_discarded, ag.lost_samples))
