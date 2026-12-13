from machine import I2C, Pin, PWM # type: ignore
from micropython import const  # type: ignore
from time import ticks_ms, ticks_diff
import math
from struct import pack, unpack
from array import array


'''
FROM QST QMC5883L Datasheet [https://nettigo.pl/attachments/440]
-----------------------------------------------
    MODE CONTROL (MODE)
    Standby         0x00
    Continuous      0x01

OUTPUT DATA RATE (ODR)
    10Hz            0x00
    50Hz            0x04
    100Hz           0x08
    200Hz           0x0C

FULL SCALE (RNG)
    2G              0x00
    8G              0x10

OVER SAMPLE RATIO (OSR)
    512             0x00
    256             0x40
    128             0x80
    64              0xC0
'''


class QMC5883L:

    def __init__(self, i2c, address=30):
        self.i2c = i2c
        self.address = address
        i2c.writeto_mem(self.address, 0x0B, bytearray([0x01]))
        i2c.writeto_mem(self.address, 0x09, bytearray([0x01 | 0x04 | 0x00 | 0x00]))  # mode|odr |rng |osr

    def read(self):
        # Compass Raw Data
        data = self.i2c.readfrom_mem(self.address, 0x00, 6)
        """
        x: int = (self._translate_pair(data[1], data[0]))
        y: int = (self._translate_pair(data[3], data[2]))
        z: int = (self._translate_pair(data[5], data[4]))
        
        """
        #
        x = ((data[1] << 8) | data[0])
        y = ((data[3] << 8) | data[2])
        z = ((data[5] << 8) | data[4]) 
      
        # aplly sign to usint 16
        x = x - (1 << 16) if x & (1 << 15) else x
        y = y - (1 << 16) if y & (1 << 15) else y
        z = z - (1 << 16) if z & (1 << 15) else z
        
        return x, y, z
    
    def _translate_pair(self, high: int, low: int) -> int:
        """Converts a byte pair to a usable value. Borrowed from
        https://github.com/m-rtijn/mpu6050/blob/0626053a5e1182f4951b78b8326691a9223a5f7d/mpu6050/mpu6050.py#L76C39-L76C39."""
        
        value = (high << 8) + low
        if value >= 0x8000:
            value = -((65535 - value) + 1)
        return value

    @staticmethod
    def heading(x, y, z, md, magdec) -> float:
        
        # Board Orientation: Sensor Foward, Y axis UP   
        heading = math.atan2(x/md, -z/md) + magdec * (math.pi/180)
        #heading = math.atan2(-x/md, z/md) + magdec * (math.pi/180)

        # -pi to pi -> 0 to 360 Corretion
        if heading < 0:
            heading += 2 * math.pi

        return heading

    def format_result(self, x, y, z):
        degrees, minutes = self.heading(x, y)
        return 'X: {:.4f}, Y: {:.4f}, Z: {:.4f}, Heading: {}° {}′ '.format(x, y, z, degrees, minutes)


# COMPASS -------------------------------------------------------
# 1.5 (beta IA): se agregan
#   - corrección de hierro blando simple (escala por eje) además del offset,
#     guardada en compass_cal15.bin (el compass_config.bin de 1.4 se sigue
#     leyendo y escribiendo por compatibilidad);
#   - sample() acepta el rumbo ya compensado por inclinación (lo calcula el
#     AHRS en imu.py). Si no se lo pasa, usa el cálculo de 1.4.
#   - I2C a 400 kHz (se configura en imu.py).
class Compass():
    # FC = const(0.02)
    # FC = const(0.05)
    FC = const(0.01)

    def __init__(self, i2c: I2C, cfg=None) -> None:
        # 1.6: coeficiente del filtro desde config.py (COMPASS_FC)
        if cfg is not None:
            self.FC = cfg.COMPASS_FC

        # Compass (1.7: si no está, se sigue sin compás)
        self.ok = False
        try:
            address_compass = i2c.scan()[0]
            self.compass = QMC5883L(i2c, address_compass)
            self.ok = True
        except Exception as e:
            self.compass = None
            print("ERROR: no se detecta el compás ({!r}). Sin rumbo ni direcciones; "
                  "se reintenta cada 60 s.".format(e))

        self.compass_config = self.read_compass_config()
        self.compass_scale = self.read_compass_scale()
        self.mxf, self.myf, self.mzf, self.mdf = [0, 0, 0, 0]

        self.debug_compass = False
        self.verbose_counter = 0
        self.compass_last = ticks_ms()
      
        # Outputs
        self.heading_pin = PWM(Pin(0), freq=50000, duty_u16=0)    
        self.wind_dir_pin = PWM(Pin(1), freq=50000, duty_u16=0)
        #####

    def sample(self, compass_values: tuple, wind_dir: float, verbose_values: bool, heading=None) -> tuple:
        x, y, z, md = compass_values

        self.mxf = self.mxf + self.FC*(x - self.mxf)
        self.myf = self.myf + self.FC*(y - self.myf)
        self.mzf = self.mzf + self.FC*(z - self.mzf)
        self.mdf = self.mdf + self.FC*(md - self.mdf)
        if heading is None:
            degrees = math.degrees(self.compass.heading(self.mxf, self.myf,
                                                        -self.mzf, self.mdf, 0)) % 360
        else:
            degrees = heading % 360
        cwd = self.wind_dir_heading_correction(wind_dir, degrees)

        # Display debug tab-separated values
        if self.debug_compass and verbose_values:
            # self.compass_config = [0, -150, 140, 0]

            print("Secs:\t", round(ticks_ms()/1000, 2), "\t", end='')
            print(round(self.mxf, 2), "\t", round(self.myf, 2),
                  "\t", round(self.mzf, 2), "\t", end='')
            print("Heading:\t", round(degrees, 2), "\n", end='')
            print("WindDir:\t", round(wind_dir, 2), "\t", end='')
            print("CorrectedWindDir:\t", round(cwd, 2), end='')
            print("\n")

        return cwd, degrees

    def reinit(self, i2c):
        """1.6: vuelve a configurar el QMC5883L después de recuperar el bus."""
        addr = self.compass.address if self.compass is not None else 0x0D
        self.compass = QMC5883L(i2c, addr)

    def get_compass(self):
        x, y, z = self.compass.read()
        
        x = (x - self.compass_config[0]) * self.compass_scale[0]
        y = (y - self.compass_config[1]) * self.compass_scale[1]
        z = (z - self.compass_config[2]) * self.compass_scale[2]
        
        md = math.sqrt(x*x + y*y + z*z)
        
        # print(x, y, z, md)
        return x, y, z, md

    def change_debug(self) -> None:
        self.debug_compass = not self.debug_compass
        if self.debug_compass:
            print("# DC activado. Cada 0,2 s, dos líneas:")
            print("#   Secs: tiempo [s] | mx  my  mz: compás filtrado (calibrado) | Heading: rumbo de salida [°]")
            print("#   WindDir: veleta [°] | CorrectedWindDir: viento corregido por rumbo [°]")
        else:
            print("# DC desactivado")

    def calibration(self, feed=None) -> None:
        mxmg = [-9999, -9999, -9999]
        mimg = [9999, 9999, 9999]

        start_time = ticks_ms()
        print("Calibrating Compass...")

        self.compass_config = [0, 0, 0, 0]
        self.compass_scale = [1.0, 1.0, 1.0]
        #while ticks_diff(ticks_ms(), start_time) < 30000:
        while ticks_diff(ticks_ms(), start_time) < 30000:
            if feed is not None:
                feed()          # watchdog (si está activo)
            x, y, z, _ = self.get_compass()
            mxmg[0] = max(x, mxmg[0])
            mimg[0] = min(x, mimg[0])
            mxmg[1] = max(y, mxmg[1])
            mimg[1] = min(y, mimg[1])
            mxmg[2] = max(z, mxmg[2])
            mimg[2] = min(z, mimg[2])

            #print(".")
            #print(ticks_diff(ticks_ms(), start_time))

        # Calc Bias
        self.compass_config[0] = (mxmg[0] + mimg[0])/2
        self.compass_config[1] = (mxmg[1] + mimg[1])/2
        self.compass_config[2] = (mxmg[2] + mimg[2])/2
        self.compass_config[3] = abs(mxmg[2])

        print(mxmg[0], end='\t')
        print(mxmg[1], end='\t')
        print(mxmg[2])

        print(mimg[0], end="\t")
        print(mimg[1], end="\t")
        print(mimg[2])

        print(self.compass_config[0], end="\t")
        print(self.compass_config[1], end="\t")
        print(self.compass_config[2], end='\n\n\n')

        # Escala por eje (hierro blando simplificado): iguala los semiejes
        r = [(mxmg[i] - mimg[i]) / 2 for i in range(3)]
        if min(r) > 0:
            ravg = (r[0] + r[1] + r[2]) / 3
            self.compass_scale = [ravg / r[i] for i in range(3)]
        print("Scale:", self.compass_scale)

        # write Bias to EEProm-165.14	117.76
        self.save_compass_config(self.compass_config)
        self.save_compass_scale(self.compass_scale)

    @staticmethod
    def wind_dir_heading_correction(wd: float, hd: float) -> float:
        cwd = wd + hd
        return cwd if cwd < 360 else cwd - 360

    @staticmethod
    def read_compass_config() -> list[int]:
        try:
            config = []
            with open('compass_config.bin', 'rb') as cfg:
                # Read 4 floats
                config = [unpack('>f', cfg.read(4))[0] for _ in range(4)]
            return config
        except:
            return [0, 0, 0, 0]

    @staticmethod
    def read_compass_scale() -> list:
        try:
            with open('compass_cal15.bin', 'rb') as cfg:
                return [unpack('>f', cfg.read(4))[0] for _ in range(3)]
        except:
            return [1.0, 1.0, 1.0]

    @staticmethod
    def save_compass_scale(scale: list) -> None:
        try:
            with open('compass_cal15.bin', 'wb') as cfg_file:
                for v in scale:
                    cfg_file.write(pack('>f', v))
        except Exception as e:
            print(e)

    @staticmethod
    def save_compass_config(bias: list[float]) -> None:
        print(bias)
        try:
            with open('compass_config.bin', 'wb') as cfg_file:
                for bias_axis in bias:
                    cfg_file.write(pack('>f', bias_axis))
        except Exception as e:
            print(e)
            raise ValueError("Error saving compass bias")
