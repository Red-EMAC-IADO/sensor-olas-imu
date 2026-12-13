import machine  # type: ignore
from micropython import const  # type: ignore
from machine import I2C, Pin, PWM, UART  # type: ignore
from time import ticks_ms, ticks_diff
import math
from libs.utitlities import *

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
    return cwd if cwd < 360 else cwd - 360

# Yaw 180
def wave_dir_incoming_correction(wd: float) -> float:
    cwd = wd - 180
    return cwd if cwd > 0 else cwd + 360

#
def calc_mode(arr: list[int]):
    if not arr:
        return

    # Create a dictionary to count the frequency of each number
    frequencies = {}
    for num in arr:
        if num in frequencies:
            frequencies[num] += 1
        else:
            frequencies[num] = 1
    
    # Find the number with the maximum frequency
    mode = None
    max_frequency = 0
    for num, frequency in frequencies.items():
        if frequency > max_frequency:
            mode = num
            max_frequency = frequency

    return mode


class MPU6050:
    """Class for reading gyro rates and acceleration data from an MPU-6050 module via I2C."""

    def __init__(self, i2c: machine.I2C, address: int = 0x68):
        """
        Creates a new MPU6050 class for reading gyro rates and acceleration data.
        :param i2c: A setup I2C module of the machine module.
        :param address: The I2C address of the MPU-6050 you are using (0x68 is the default).
        """
        self.address = address
        self.i2c = i2c

    def wake(self) -> None:
        """Wake up the MPU-6050."""
        self.i2c.writeto_mem(self.address, 0x6B, bytes([0x01]))

    def sleep(self) -> None:
        """Places MPU-6050 in sleep mode (low power consumption). Stops the internal reading of new data. Any calls to get gyro or accel data while in sleep mode will remain unchanged - the data is not being updated internally within the MPU-6050!"""
        self.i2c.writeto_mem(self.address, 0x6B, bytes([0x40]))

    def who_am_i(self) -> int:
        """Returns the address of the MPU-6050 (ensure it is working)."""
        return self.i2c.readfrom_mem(self.address, 0x75, 1)[0]

    def read_temperature(self) -> float:
        """Reads the temperature, in celsius, of the onboard temperature sensor of the MPU-6050."""
        data = self.i2c.readfrom_mem(self.address, 0x41, 2)
        raw_temp: float = self._translate_pair(data[0], data[1])
        temp: float = (raw_temp / 340.0) + 36.53
        return temp

    def read_gyro_range(self) -> int:
        """Reads the gyroscope range setting."""
        return self._hex_to_index(self.i2c.readfrom_mem(self.address, 0x1B, 1)[0])

    def write_gyro_range(self, range: int) -> None:
        """Sets the gyroscope range setting."""
        self.i2c.writeto_mem(self.address, 0x1B, bytes(
            [self._index_to_hex(range)]))

    def read_gyro_data(self) -> tuple[float, float, float]:
        """Read the gyroscope data, in a (x, y, z) tuple."""

        # set the modified based on the gyro range (need to divide to calculate)
        gr: int = self.read_gyro_range()
        modifier: float = None
        if gr == 0:
            modifier = 131.0
        elif gr == 1:
            modifier = 65.5
        elif gr == 2:
            modifier = 32.8
        elif gr == 3:
            modifier = 16.4

        # read data
        # read 6 bytes (gyro data)
        data = self.i2c.readfrom_mem(self.address, 0x43, 6)
        x: float = (self._translate_pair(data[0], data[1])) / modifier
        y: float = (self._translate_pair(data[2], data[3])) / modifier
        z: float = (self._translate_pair(data[4], data[5])) / modifier

        return (x, y, z)

    def read_accel_range(self) -> int:
        """Reads the accelerometer range setting."""
        return self._hex_to_index(self.i2c.readfrom_mem(self.address, 0x1C, 1)[0])

    def write_accel_range(self, range: int) -> None:
        """Sets the gyro accelerometer setting."""
        self.i2c.writeto_mem(self.address, 0x1C, bytes(
            [self._index_to_hex(range)]))

    def read_accel_data(self) -> tuple[float, float, float]:
        """Read the accelerometer data, in a (x, y, z) tuple."""

        # set the modified based on the gyro range (need to divide to calculate)
        ar: int = self.read_accel_range()
        modifier: float = None
        if ar == 0:
            modifier = 16384.0
        elif ar == 1:
            modifier = 8192.0
        elif ar == 2:
            modifier = 4096.0
        elif ar == 3:
            modifier = 2048.0

        # read data
        # read 6 bytes (accel data)
        data = self.i2c.readfrom_mem(self.address, 0x3B, 6)
        x: float = (self._translate_pair(data[0], data[1])) / modifier
        y: float = (self._translate_pair(data[2], data[3])) / modifier
        z: float = (self._translate_pair(data[4], data[5])) / modifier

        return (x, y, z)

    def read_lpf_range(self) -> int:
        return self.i2c.readfrom_mem(self.address, 0x1A, 1)[0]

    def write_lpf_range(self, range: int) -> None:
        """
        Sets low pass filter range.
        :param range: Low pass range setting, 0-6. 0 = minimum filter, 6 = maximum filter.
        """

        # check range
        if range < 0 or range > 6:
            raise Exception("Range '" + str(range) +
                            "' is not a valid low pass filter setting.")

        self.i2c.writeto_mem(self.address, 0x1A, bytes([range]))

    #### UTILITY FUNCTIONS BELOW ####

    def _translate_pair(self, high: int, low: int) -> int:
        """Converts a byte pair to a usable value. Borrowed from https://github.com/m-rtijn/mpu6050/blob/0626053a5e1182f4951b78b8326691a9223a5f7d/mpu6050/mpu6050.py#L76C39-L76C39."""
        value = (high << 8) + low
        if value >= 0x8000:
            value = -((65535 - value) + 1)
        return value

    def _hex_to_index(self, range: int) -> int:
        """Converts a hexadecimal range setting to an integer (index), 0-3. This is used for both the gyroscope and accelerometer ranges."""
        if range == 0x00:
            return 0
        elif range == 0x08:
            return 1
        elif range == 0x10:
            return 2
        elif range == 0x18:
            return 3
        else:
            raise Exception(
                "Found unknown gyro range setting '" + str(range) + "'")

    def _index_to_hex(self, index: int) -> int:
        """Converts an index integer (0-3) to a hexadecimal range setting. This is used for both the gyroscope and accelerometer ranges."""
        if index == 0:
            return 0x00
        elif index == 1:
            return 0x08
        elif index == 2:
            return 0x10
        elif index == 3:
            return 0x18
        else:
            raise Exception("Range index '" + index +
                            "' invalid. Must be 0-3.")


class AccelerometerGyro():
    NWMAX = const(50)               # Max length for vectors
    NMAVG = const(10)               # Max length for Noving Average
    MIN_WAVE_HTH = const(0.1)         # Minimun Wave Heigth (mts)
    MAX_WAVE_HTH = const(10.00)        # Maximun Wave Heigth (mts)
    MIN_WAVE_PER = const(1000)        # Minimun Wave Period (millisec)
    MAX_WAVE_PER = const(40000)       # Maximun Wave Period (millisec)

    # 0 = AVG with STD;  1 = AVG of 1/3; 2 = AVG of 1/10
    TYPE_AN_OUT = const(1)

    # Digital_High_Pass_Filter Config @ 20ms #0.993, 0.9935, 0.994
    DHPF_COEF = const(0.993)
    DHPF_COEF_INDIVIDUAL = const(0.990)

    # Rangos
    # 10 metros 3.3V (sal max 3.3V)
    METERS_TO_BIN = 6553.5 #9929.5
    # 50 segundos 3.3V (sal max 3.3V)
    SECONDS_TO_BIN = 1310.7 #1985.9

    def __init__(self, i2c: I2C, Use_SERIALOUT = False, Sim_Mode = False) -> None:
        # Acelerometer
        address_accelerometer = i2c.scan()[0]
        self.accelerometer = MPU6050(i2c, address_accelerometer)
        self.accelerometer.write_accel_range(0)
        self.accelerometer.write_gyro_range(0)
        self.accelerometer.wake()
        self.ax_off, self.ay_off, self.az_off = [-0.05, 0.02, 0.05]

        # Outputs
        self.wave_dir_out = PWM(Pin(2), freq=50000, duty_u16=0)
        self.wave_h = PWM(Pin(3), freq=50000, duty_u16=0)
        self.wave_t = PWM(Pin(4), freq=50000, duty_u16=0)
            
        #
        if Use_SERIALOUT:
            self.uart_1 = create_serial_uart()
            self.uart_1.write("EMAC IMU Sensor Ready. \n")
            print(self.uart_1)
        else:
            self.uart_1 = None

        # Accelerometer Values
        self.lastmillis = ticks_ms()
        self.lastwrite = 0
        self.t_start = 0
        self.ai = 0

        # Acceleration Moving Average
        self.mvg_avg = [0 for _ in range(self.NMAVG)]
        self.hs = [0 for _ in range(self.NWMAX)]
        self.ht = [0 for _ in range(self.NWMAX)]
        self.iw = 0
        self.nw = 0
        self.PERIODS = [120, 290, 590, 1190, 1790]
        self.wp = 2  # Write To Terminal and DA each 9.5 min (590 sec)
        self.wp0 = 0
        self.w_data_time = False
        self.dt = 0
        self.acc = [0, 0]
        self.acc_x = [0, 0]
        self.acc_y = [0, 0]
        self.acc_z = [0, 0]
        self.vel = [0, 0]
        self.vel_x = [0, 0]
        self.vel_y = [0, 0]
        self.vel_z = [0, 0]
        self.pos = [0, 0]
        self.acc_hpf = [0, 0]
        self.acc_x_hpf = [0, 0]
        self.acc_y_hpf = [0, 0]
        self.acc_z_hpf = [0, 0]
        self.vel_hpf = [0, 0]
        self.vel_x_hpf = [0, 0]
        self.vel_y_hpf = [0, 0]
        self.vel_z_hpf = [0, 0]
        self.pos_hpf = [0, 0]
        self.hs = [0 for _ in range(self.NWMAX)]
        self.ts = [0 for _ in range(self.NWMAX)]
        self.wave_dir_relative = [0 for _ in range(self.NWMAX)]
        self.wave_dir_relative_cc = [0 for _ in range(self.NWMAX)]
        self.wave_dir_instantaneous = 0
        self.start_ZDC = True
        self.pmax = -10000
        self.pmin = 10000

        self.max_abs = -10000
        self.max_values = (0, 0, 0)
        self.vmax = -10000
        self.max_values_array = []

        self.wheight = 0
        self.wperiod = 0

        self.simulate_mode = Sim_Mode
        self.debug_accelerometer = False
        self.debug_count = 0

        self.ax, self.ay, self.az, self.am, self._as = 0, 0, 0, 0, 0

        # SD Card Check
        self.has_sd_card = check_mount_sd()
        if self.has_sd_card:
            # create a new file
            self.fnamedata = get_file_name()
            print("New Filename: ", self.fnamedata)

    ####
    def sample(self, values, heading):
        self.ai0 = self.ai  # Save last data
        self.heading = heading
        last_x, last_y, last_z = self.ax, self.ay, self.az
        self.ax, self.ay, self.az, self.am, self._as = values
        
        # Define by Board Orientation
        self.az = -self.az
        self.ai = self.am if self.ay >= 0 else -self.am

        # ---------- Debug - Test - Simulate Mode ---------
        if self.simulate_mode:
            P = 10  # Period seg
            T = ticks_ms()/1000  # Sec from boot
            A = 0.125   # Amplitude in g (1.05 at T 2s = 2 m Amplitude)
            self.ai = self.ai + A*math.sin(6.283*T*(1/P))
        # ----------------------------------

        # Moving Average
        # Average from Raw Data
        self.ai = self.moving_average(self.mvg_avg, self.ai)

        # Digital_High_Pass_Filter
        self.acc_hpf[0] = self.acc_hpf[1]
        self.acc_hpf[1] = self.DHPF_COEF * \
            (self.acc_hpf[1] + self.ai - self.ai0)

        self.acc_x_hpf[0] = self.acc_x_hpf[1]
        self.acc_x_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.acc_x_hpf[1] + self.ax - last_x)

        self.acc_y_hpf[0] = self.acc_y_hpf[1]
        self.acc_y_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.acc_y_hpf[1] + self.ay - last_y)

        self.acc_z_hpf[0] = self.acc_z_hpf[1]
        self.acc_z_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.acc_z_hpf[1] + self.az - last_z)

        #
        #  if self.movement_calibration(ax, ay, az):
        #
        self.dt = ticks_diff(ticks_ms(), self.lastmillis)
        self.lastmillis = ticks_ms()

        # G -> to m/s2
        self.acc[0] = self.acc[1]
        self.acc[1] = self.acc_hpf[1] * 9.80665  # by Gravity

        # acceleraion in x,y,z
        self.acc_x[0] = self.acc_x[1]
        self.acc_x[1] = self.acc_x_hpf[1] * 9.80665  # by Gravity

        self.acc_y[0] = self.acc_y[1]
        self.acc_y[1] = self.acc_y_hpf[1] * 9.80665  # by Gravity

        self.acc_z[0] = self.acc_z[1]
        self.acc_z[1] = self.acc_z_hpf[1] * 9.80665  # by Gravity

        #  Integral of Acceleration ( acceleration to velocity )
        self.vel[0] = self.vel[1]
        self.vel[1] = self.vel[0] + (self.dt/2000)*(self.acc[1] + self.acc[0])

        self.vel_x[0] = self.vel_x[1]
        self.vel_x[1] = self.vel_x[0] + \
            (self.dt/2000)*(self.acc_x[1] + self.acc_x[0])

        self.vel_y[0] = self.vel_y[1]
        self.vel_y[1] = self.vel_y[0] + \
            (self.dt/2000)*(self.acc_y[1] + self.acc_y[0])

        self.vel_z[0] = self.vel_z[1]
        self.vel_z[1] = self.vel_z[0] + \
            (self.dt/2000)*(self.acc_z[1] + self.acc_z[0])

        # Digital_High_Pass_Filter
        self.vel_hpf[0] = self.vel_hpf[1]
        self.vel_hpf[1] = self.DHPF_COEF * \
            (self.vel_hpf[1] + self.vel[1] - self.vel[0])

        self.vel_x_hpf[0] = self.vel_x_hpf[1]
        self.vel_x_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.vel_x_hpf[1] + self.vel_x[1] - self.vel_x[0])

        self.vel_y_hpf[0] = self.vel_y_hpf[1]
        self.vel_y_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.vel_y_hpf[1] + self.vel_y[1] - self.vel_y[0])

        self.vel_z_hpf[0] = self.vel_z_hpf[1]
        self.vel_z_hpf[1] = self.DHPF_COEF_INDIVIDUAL * \
            (self.vel_z_hpf[1] + self.vel_z[1] - self.vel_z[0])

        # Integral of Velocity ( velocity to postition )
        self.pos[0] = self.pos[1]
        self.pos[1] = self.pos[0] + \
            (self.dt/2000)*(self.vel_hpf[1] + self.vel_hpf[0])

        # Digital_High_Pass_Filter
        self.pos_hpf[0] = self.pos_hpf[1]
        self.pos_hpf[1] = self.DHPF_COEF * \
            (self.pos_hpf[1] + self.pos[1] - self.pos[0])

        if not self.movement_calibration():
            # Promediando los valores de ángulos
            if self.vel_y_hpf[1] > 0:
                # Module
                module = math.sqrt(self.vel_x_hpf[1]**2 + self.vel_z_hpf[1]**2)     
                if module > self.vmax:
                    self.vmax = module
                    self.max_values = self.vel_x_hpf[1], self.vel_y_hpf[1], self.vel_z_hpf[1]

            # Zero Down Cross (1.20= Ht, 20% compensation for buoy hydrodynamics inefficient)
            if self.zero_down_cross(1.20):
                #  Instantaneous data Wave
                HTsts = "\t".join(["{:.0f}".format(self.lastmillis / 1000),
                                   str(self.nw),                           
                                   "{:.2f}".format(self.wheight),
                                   "{:.2f}".format(self.wperiod / 1000),
                                   "{:.0f}".format(self.wave_dir_instantaneous)                                   
                                   ])    
                
                # To terminal             
                print("$HT", HTsts)
                
                # To Serial UART
                if self.uart_1 is not None:
                    self.uart_1.write('$HT\t')
                    self.uart_1.write(HTsts)
                    self.uart_1.write('\n')
                
                # To SD card
                if self.has_sd_card:                    
                    save_data(data = HTsts , path = self.fnamedata)


        # Write Data each PERIODS[WP]
        self.wp0 = (ticks_diff(self.lastmillis, self.lastwrite)/1000)
        if self.wp0 <= 0:
            self.wp0 = 0
        if self.wp0 >= self.PERIODS[self.wp]:
            # self.w_data_time = True
            self.write_data_waves()
            self.nw = 0
            self.lastwrite = self.lastmillis

        if self.debug_accelerometer:
            self.debug_count += 1
            if self.debug_count % 5 == 0:
                self.debug_count = 0
                self.acelerometer_raw_data()

    def get_accel(self) -> tuple:
        # Read raw accel measurements from device
        ax, ay, az = self.accelerometer.read_accel_data()

        # offset correction
        ax = ax + self.ax_off
        ay = ay + self.ay_off
        az = az + self.az_off

        # Module
        am = math.sqrt(ax*ax + ay*ay + az*az)
        _as = abs(ax) + abs(ay) + abs(az)

        return (ax, ay, az, am, _as)

    def movement_calibration(self) -> bool:
        if ticks_ms() < 30000:
            self.pos = [0, 0]
            self.vel = [0, 0]
            self.reset_vectors()
            self.start_ZDC = True
            self.lastmillis = ticks_ms()
            return True
        else:
            return False

    def reset_vectors(self):
        self.iw = 0
        self.nw = 0
        self.hs = [0 for _ in range(self.NWMAX)]
        self.ts = [0 for _ in range(self.NWMAX)]
        self.wave_dir_relative_cc = [0 for _ in range(self.NWMAX)]

    # Zero Down Cross
    def zero_down_cross(self, WHCorr: float) -> bool:
        self.wheight = 0
        self.wperiod = 0

        # Update Pmax and Pmin
        self.pmax = max(self.pos_hpf[1], self.pmax)
        self.pmin = min(self.pos_hpf[1], self.pmin)

        if self.vel_hpf[0] <= 0 and self.vel_hpf[1] > 0:
            if self.start_ZDC:
                # First time zero cross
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
                    self.wave_dir_instantaneous = math.degrees(math.atan2(self.max_values[0], self.max_values[2])) % 360
                    self.vmax = -10000
                    self.hs[self.iw] = wheight
                    self.ts[self.iw] = wperiod / 1000
                    self.wave_dir_relative_cc[self.iw] = math.trunc(self.wave_dir_instantaneous / 22.5) # degrees to co-quadrants
                    self.nw += 1
                    self.iw += 1
                    if self.iw > self.NWMAX - 1:
                        self.iw = 0
                    return True
        return False

    ####
    def write_data_waves(self):
        h13sd, t13sd, h13sh, t13sh = 0, 0, 0, 0
        h10sh, t10sh, hmax, tmax = 0, 0, 0, 0
        wdmode, wd10, wd13 = 0, 0, 0

        # Waves Statistic
        if self.nw > self.NWMAX/3:
            self.nw = min(self.nw, self.NWMAX)
            h13sd = self.get_mean_value_with_STD(self.hs)
            t13sd = self.get_mean_value_with_STD(self.ts)
            wdmode = calc_mode(self.wave_dir_relative_cc[:self.nw]) * 22.5
            h13sh, t13sh, wd13, h10sh, t10sh, wd10, hmax, tmax = self.signif_height(self.iw,
                                                                                    self.hs,
                                                                                    self.ts,
                                                                                    self.wave_dir_relative_cc)
            #wdmode = wave_dir_heading_correction(wdmode, self.heading)
            #wd13 = wave_dir_heading_correction(wd13, self.heading)
            #wd10 = wave_dir_heading_correction(wd10, self.heading)

        # The temperature sensor is -40 to +85 degrees Celsius.
        # temp0 = ( ( (float) accelgyro.getTemperature() + 12412.0 ) / 340.0 ) - TPOFF

        # Write Digital Values
        WSTS = "\t".join(["{:.0f}".format(ticks_ms()/ 1000),
                          "{:.2f}".format(h13sh),
                          "{:.2f}".format(t13sh),
                          "{:.2f}".format(wd13),
                          "{:.2f}".format(h10sh),
                          "{:.2f}".format(t10sh),
                          "{:.2f}".format(wd10),
                          "{:.2f}".format(hmax),
                          "{:.2f}".format(tmax),                          
                          "{:.0f}".format(wdmode),
                          "{:.2f}".format(self.heading),                          
                          "{:.2f}".format(wave_dir_heading_correction(wdmode,self.heading))                           
                          ])
        
        # To Terminal 
        print("$WSTS\t", WSTS)            
        
        # Write To UART
        if self.uart_1 is not None:
            self.uart_1.write('$WSTS\t')
            self.uart_1.write(WSTS)
            self.uart_1.write('\n')

        # Write output;  # 0 = AVG with STD;  1 = AVG of 1/3; 2 = AVG of 1/10
        if self.TYPE_AN_OUT == 0:
            wave_h_duty = max(min(int(h13sd * self.METERS_TO_BIN), 65535), 0)
            wave_t_duty = max(min(int(t13sd * self.SECONDS_TO_BIN), 65535), 0)
            wave_dir_duty = int((wave_dir_heading_correction(wdmode,self.heading)/360) * 65535 ) 
            wave_dir_duty = max(min(wave_dir_duty, 65535), 0)
            self.wave_h.duty_u16(wave_h_duty)
            self.wave_t.duty_u16(wave_t_duty)
            self.wave_dir_out.duty_u16(wave_dir_duty)
            print("Heading:", self.heading,
                  "Relative wave dir:", wdmode,
                  "Absolute wave dir:", wave_dir_heading_correction(wdmode,self.heading))
            
        elif self.TYPE_AN_OUT == 1:
            wave_h_duty = max(min(int(h13sh * self.METERS_TO_BIN), 65535), 0)
            wave_t_duty = max(min(int(t13sh * self.SECONDS_TO_BIN), 65535), 0)
            wave_dir_duty = int((wave_dir_heading_correction(wd13,self.heading)/360) * 65535 )
            wave_dir_duty = max(min(wave_dir_duty, 65535), 0)
            self.wave_h.duty_u16(wave_h_duty)
            self.wave_t.duty_u16(wave_t_duty)
            self.wave_dir_out.duty_u16(wave_dir_duty)
            print("Heading:", self.heading,
                  "Relative wave dir:", wd13,
                  "Absolute wave dir:", wave_dir_heading_correction(wd13,self.heading))
            
        elif self.TYPE_AN_OUT == 2:
            wave_h_duty = max(min(int(h10sh * self.METERS_TO_BIN), 65535), 0)
            wave_t_duty = max(min(int(t10sh * self.SECONDS_TO_BIN), 65535), 0)
            wave_dir_duty = int((wave_dir_heading_correction(wd10,self.heading)/360) * 65535 )
            wave_dir_duty = max(min(wave_dir_duty, 65535), 0)
            self.wave_h.duty_u16(wave_h_duty)
            self.wave_t.duty_u16(wave_t_duty)
            self.wave_dir_out.duty_u16(wave_dir_duty)
            print("Heading:", self.heading,
                  "Relative wave dir:", wd10,
                  "Absolute wave dir:", wave_dir_heading_correction(wd10,self.heading))           
            
        else:
            wave_h_duty = max(min(int(h13sh * self.METERS_TO_BIN), 65535), 0)
            wave_t_duty = max(min(int(t13sh * self.SECONDS_TO_BIN), 65535), 0)
            wave_dir_duty = int((wind_dir_heading_correction(wdmode, self.heading)/ 360) * 65535 )
            wave_dir_duty = max(min(wave_dir_duty, 65535), 0)
            self.wave_h.duty_u16(wave_h_duty)
            self.wave_t.duty_u16(wave_t_duty)
            self.wave_dir_out.duty_u16(wave_dir_duty)

        self.reset_vectors()
        
    ####        
    def calculate_wave_dir(self) -> float:
        if len(self.max_values_array) > 0:
            ax, ay, az = [], [], []
            for x, y, z in self.max_values_array:
                ax.append(x)
                ay.append(y)
                az.append(z)
            ax_prom = sum(ax) / len(ax)
            ay_prom = sum(ay) / len(ay)
            az_prom = sum(az) / len(az)
            wave_heading = math.atan2(ax_prom,  # ax
                                      -az_prom)      # -az
        else:
            wave_heading = math.atan2(self.max_values[0],  # ax
                                      -self.max_values[2])      # -az
        if wave_heading < 0:
            wave_heading += 2 * math.pi

        return math.degrees(wave_heading) % 360

    @staticmethod
    def signif_height(nws: int, hs: list[float], ts: list[float], wd: list[int]) -> tuple[float]:
        h13, t13, h10, t10 = 0, 0, 0, 0
        wd13, wd10 = 0, 0
        xwd13, ywd13, xwd10, ywd10 = 0, 0, 0, 0
        k, imax = 0, 0
        vw1, vw2, vw3, vw4 = [], [], [], []
        wd5, wd6 = [], []

        for i in range(nws):
            vw1.append(hs[i])
            vw3.append(ts[i])
            wd5.append(wd[i])
            vw2.append(0)
            vw4.append(0)
            wd6.append(0)

        for i in range(nws):
            for j in range(nws-i):
                if vw1[j] > vw2[i]:
                    vw2[i] = vw1[j]
                    vw4[i] = vw3[j]
                    wd6[i] = wd5[j]
                    imax = j
            k = 0
            for j in range(nws-i):
                if j != imax:
                    vw1[k] = vw1[j]
                    vw3[k] = vw3[j]
                    wd5[k] = wd5[j]
                    k = k+1

        n13 = round(nws/3)
        n10 = round(nws/10)

        # Average 1/3
        for i in range(n13):
            h13 += vw2[i]
            t13 += vw4[i]
            # xwd13 += math.cos(math.radians(wd6[i]*22.5))
            # ywd13 += math.sin(math.radians(wd6[i]*22.5))

        try:
            h13sh = h13/n13
            t13sh = t13/n13
        except:
            h13sh = 0
            t13sh = 0
        # wd13 = mode(wd6[:n13])*22.5
        # wd13 = math.degrees(math.atan2(ywd13, xwd13)) - 180
        wd13 = calc_mode(wd6[:n13])*22.5
        wd13 = wd13 if wd13 > 0 else wd13 + 360

        # Average 1/10
        for i in range(n10):
            h10 = h10 + vw2[i]
            t10 = t10 + vw4[i]
            # xwd10 += math.cos(math.radians(wd6[i]*22.5))
            # ywd10 += math.sin(math.radians(wd6[i]*22.5))

        try:
            h10sh = h10/n10
            t10sh = t10/n10
        except:
            h10sh = 0
            t10sh = 0

        # wd10 = math.degrees(math.atan2(ywd10, xwd10)) - 180
        wd10 = calc_mode(wd6[:n10])*22.5
        wd10 = wd10 if wd10 > 0 else wd10 + 360

        hmax = vw2[0]
        tmax = vw4[0]
        return h13sh, t13sh, wd13, h10sh, t10sh, wd10, hmax, tmax

    @staticmethod
    def get_mean_value_with_STD(values: list) -> float:
        n = len(values)
        avg = sum(values) / n  # Avg

        # STD
        add = 0
        for i in values:
            add += (i - avg)*(i - avg)

        std = math.sqrt(add / n)

        # avg without > values STD
        add = 0
        j = 0
        for i in values:
            if abs(i-avg) <= std:
                add += i
                j += 1

        return (add / j) if j > 0 else 0

    @staticmethod
    def moving_average(values: list, x: float) -> float:
        values.pop(0)             # Remove first value
        values.append(x)          # Put new value
        return sum(values) / len(values)

    def acelerometer_raw_data(self):
        print("$RAW", ticks_ms(), self.dt,
              self.ax, self.ay, self.az,
              self.acc_hpf[1], self.vel_hpf[1],
              self.pos_hpf[1], sep="\t")

    def change_debug(self):
        self.debug_accelerometer = not self.debug_accelerometer
