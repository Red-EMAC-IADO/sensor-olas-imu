# EMAC IMU 1.5 (beta IA)
# Basado en 1.4 (beta SD). Cambios:
#   - I2C a 400 kHz (lecturas más cortas dentro de la interrupción de 20 ms).
#   - Se lee el giróscopo y se estima la actitud con un AHRS (libs/ahrs.py).
#   - Las aceleraciones se llevan a ejes de Tierra (Arriba, Norte, Este) y se
#     entregan al cálculo de dirección de olas.
#   - El rumbo (heading) sale del AHRS: compensado por inclinación.
#   - service(): trabajo pesado (FFT y escritura de estadísticos) desde el
#     lazo principal.

from micropython import const  # type: ignore
from machine import Pin, I2C, PWM, Timer, ADC, WDT  # type: ignore
from time import sleep, ticks_ms, ticks_us, ticks_diff
import math
from libs.accelerometer_gyro import AccelerometerGyro
from libs.compass import Compass
from libs.ahrs import Mahony
from libs.utitlities import *

G = 9.80665
DEG2RAD = math.pi / 180


class IMU:
    SAMPINTERVAL = const(20)  # Sample Interval for IMU Calculations millisecs
    FC = 0.02
    I2C_FREQ = 400000

    # Declinación magnética local [°] (positiva al Este). Se suma al rumbo y a
    # las direcciones de ola. 0 = todo referido al norte magnético (como 1.4).
    MAGDEC = 0.0

    # ------------------------------------------------------------------
    # Mapeo de ejes de cada sensor a los ejes de la boya F (FRENTE),
    # R (DERECHA), D (ABAJO). Cada entrada: (índice del eje del sensor, signo).
    # Valores deducidos del firmware 1.4 (placa con Y hacia ARRIBA):
    #   MPU6050  (1.4 usa -az como frente y ay como arriba)
    #   QMC5883L (1.4 calcula rumbo = atan2(mx, mz))
    # VERIFICAR EN BANCO con el comando DO (ver README_1.5.md).
    ACC_MAP = ((2, -1), (0, 1), (1, -1))   # F=-z, R=+x, D=-y
    MAG_MAP = ((2, 1), (0, -1), (1, -1))   # F=+z, R=-x, D=-y

    GYRO_CAL_MS = const(30000)   # ventana de estimación de bias del giróscopo

    def __init__(self) -> None:
        # REMOVE COMMENT BEFORE GO TO PRODUCTION
        #self.watchdog = WDT(timeout=8000)

        i2c_accelerometer_gyro = I2C(1, sda=Pin(14), scl=Pin(15), freq=self.I2C_FREQ)
        self.accelerometer_gyro = AccelerometerGyro(i2c_accelerometer_gyro, Use_SERIALOUT=True,
                                                    Sim_Mode=False, magdec=self.MAGDEC)

        i2c_compass = I2C(0, sda=Pin(16), scl=Pin(17), freq=self.I2C_FREQ)
        self.compass = Compass(i2c_compass)

        self.ahrs = Mahony()
        self.gyro_sum = [0.0, 0.0, 0.0]
        self.gyro_n = 0
        self.gyro_cal_done = False
        self.heading = 0.0
        self.last_us = ticks_us()

        self.wind_dir_input = ADC(28)

        self.led = Pin('LED', Pin.OUT, value=1)
        self.compass.heading_pin.duty_u16(65535)
        self.compass.wind_dir_pin.duty_u16(65535)
        self.accelerometer_gyro.wave_dir_out.duty_u16(65535)
        self.accelerometer_gyro.wave_h.duty_u16(65535)
        self.accelerometer_gyro.wave_t.duty_u16(65535)
        sleep(5)
        self.led.value(0)
        self.compass.heading_pin.duty_u16(0)
        self.compass.wind_dir_pin.duty_u16(0)
        self.accelerometer_gyro.wave_dir_out.duty_u16(0)
        self.accelerometer_gyro.wave_h.duty_u16(0)
        self.accelerometer_gyro.wave_t.duty_u16(0)

        self.verbose_counter = 0
        self.write_counter = 0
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
        t0 = ticks_us()
        try:
            self.watchdog.feed()
        except:
            pass
        self.led.on()

        av = self.accelerometer_gyro.get_accel()     # (ax,ay,az,am,as,gx,gy,gz)
        cv = self.compass.get_compass()              # (mx,my,mz,md)
        wind_dir = (self.wind_dir_input.read_u16() / 50000) * 360

        now_us = ticks_us()
        dt = ticks_diff(now_us, self.last_us) / 1e6
        self.last_us = now_us
        if dt <= 0 or dt > 0.2:
            dt = self.SAMPINTERVAL / 1000

        # Bias del giróscopo: promedio en los primeros 30 s (la boya oscila
        # alrededor de cero, el promedio de la rotación de olas es ~0)
        if not self.gyro_cal_done:
            if ticks_ms() < self.GYRO_CAL_MS:
                self.gyro_sum[0] += av[5]
                self.gyro_sum[1] += av[6]
                self.gyro_sum[2] += av[7]
                self.gyro_n += 1
            else:
                if self.gyro_n > 0:
                    n = self.gyro_n
                    self.accelerometer_gyro.set_gyro_bias(self.gyro_sum[0] / n,
                                                          self.gyro_sum[1] / n,
                                                          self.gyro_sum[2] / n)
                self.gyro_cal_done = True
                self.ahrs.set_fast(False)

        # Ejes de la boya
        fF, fR, fD = self._map(av, self.ACC_MAP)
        g = (av[5] * DEG2RAD, av[6] * DEG2RAD, av[7] * DEG2RAD)
        gF, gR, gD = self._map(g, self.ACC_MAP)
        mF, mR, mD = self._map(cv, self.MAG_MAP)

        self.ahrs.update(gF, gR, gD, fF, fR, fD, mF, mR, mD, dt)

        # Aceleración en ejes de Tierra (fuerza específica + gravedad)
        eN, eE, eD = self.ahrs.to_earth(fF, fR, fD)
        up = -(eD + 1.0) * G
        aN = eN * G
        aE = eE * G
        sN, sE = self.ahrs.slopes()
        yaw = math.atan2(self.ahrs.R[1][0], self.ahrs.R[0][0]) * 57.29578
        self.heading = (yaw + self.MAGDEC) % 360

        verbose = False
        self.verbose_counter += 1
        if self.verbose_counter % 10 == 0:
            self.verbose_counter = 0
            verbose = True

        cwd, degrees = self.compass.sample(cv, wind_dir, verbose, self.heading)
        self.accelerometer_gyro.sample(av, degrees, (up, aN, aE, sN, sE))

        if self.debug_orientation and self.verbose_counter == 0 and self.write_counter % 25 == 0:
            y, p, r = self.ahrs.euler_deg()
            print("$ORI\t{:.1f}\t{:.1f}\t{:.1f}\t{:.1f}\t{:.3f}\t{:.3f}\t{:.3f}".format(
                (y + self.MAGDEC) % 360, p, r, self.ahrs.tilt_deg(), up, aN, aE))

        self.write_counter += 1
        if self.write_counter % 50 == 0:
            self.write_counter = 0
            self.compass.heading_pin.duty_u16(int((degrees / 360) * 65535))
            self.compass.wind_dir_pin.duty_u16(int((cwd / 360) * 65535))

        self.led.off()
        if self.bench:
            el = ticks_diff(ticks_us(), t0)
            self.bench_sum += el
            self.bench_n += 1
            if el > self.bench_max:
                self.bench_max = el

    def service(self):
        """Llamar desde el lazo principal."""
        self.accelerometer_gyro.service()
        if self.bench and self.bench_n >= 500:
            print("$BENCH sample us: avg {} max {}".format(self.bench_sum // self.bench_n, self.bench_max))
            self.bench_sum, self.bench_n, self.bench_max = 0, 0, 0

    ####
    def compass_calibration(self):
        self.timer.deinit()
        self.compass.calibration()
        self.timer = Timer()
        self.timer.init(mode=Timer.PERIODIC,
                        period=self.SAMPINTERVAL,
                        callback=self.sample)

    def change_orientation_debug(self):
        self.debug_orientation = not self.debug_orientation

    def change_bench(self):
        self.bench = not self.bench
        self.bench_sum, self.bench_n, self.bench_max = 0, 0, 0
