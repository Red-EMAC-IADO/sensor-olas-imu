from micropython import const  # type: ignore
from machine import Pin, I2C, PWM, Timer, ADC, WDT  # type: ignore
from time import sleep
from libs.accelerometer_gyro import AccelerometerGyro
from libs.compass import Compass
from libs.utitlities import *


class IMU:
    SAMPINTERVAL = const(20) #Sample Interval for IMU Calcluations millisecs  
    FC = 0.02

    def __init__(self) -> None:
        # REMOVE COMMENT BEFORE GO TO PRODUCTION  
        #self.watchdog = WDT(timeout=8000)

        # AcelerometerGyroscope
        i2c_accelerometer_gyro = I2C(1, sda=Pin(14), scl=Pin(15), freq=100000)
        self.accelerometer_gyro = AccelerometerGyro(i2c_accelerometer_gyro, Use_SERIALOUT=True, Sim_Mode = False)

        # Compass
        i2c_compass = I2C(0, sda=Pin(16), scl=Pin(17), freq=100000)
        self.compass = Compass(i2c_compass)

        # Input
        self.wind_dir_input = ADC(28)

        # Outputs # 5 seconds to 3.3 V
        # Hartbeat, all outputs full scale for 5 sec
        self.led = Pin('LED', Pin.OUT, value=1)        
        self.compass.heading_pin.duty_u16(65535)
        self.compass.wind_dir_pin.duty_u16(65535)
        self.accelerometer_gyro.wave_dir_out.duty_u16(65535) 
        self.accelerometer_gyro.wave_h.duty_u16(65535)
        self.accelerometer_gyro.wave_t.duty_u16(65535)              
        #self.inclination_pin = PWM(Pin(5), freq=50000, duty_u16=0)
        #self.inclination_orientation_pin = PWM(Pin(5),freq=50000, duty_u16=65535)
        
        # 5 Seconds full scale all outputs
        sleep(5)
        
        # Back to 0V
        self.led.value(0)
        self.compass.heading_pin.duty_u16(0)
        self.compass.wind_dir_pin.duty_u16(0)
        self.accelerometer_gyro.wave_dir_out.duty_u16(0)        
        self.accelerometer_gyro.wave_h.duty_u16(0)
        self.accelerometer_gyro.wave_t.duty_u16(0)
        # self.inclination_pin.duty_u16(0)
        # self.inclination_orientation_pin.duty_u16(0)


        # Angle
        self.ax_filtered, self.ay_filtered, self.az_filtered = 0, 0, 0

        # To handle prints
        self.verbose_counter = 0
        self.write_counter = 0
        # self.verbose_data = False

        self.timer = Timer()
        self.timer.init(mode=Timer.PERIODIC,
                        period=self.SAMPINTERVAL,
                        callback=self.sample)

    def sample(self, _):
        # watchdog reset function
        try: 
            self.watchdog.feed()
        except:
            pass 
        
        # Hardbeat indicator
        self.led.on()

        # Read values
        accelerometer_values = self.accelerometer_gyro.get_accel()
        compass_values = self.compass.get_compass()
        
        # win dir cal map           
        wind_dir = (self.wind_dir_input.read_u16()/50000)*360  # 50000 = 2.5V
        
        #print(accelerometer_values)
        #print(compass_values)
        #print(wind_dir) 

        verbose = False
        self.verbose_counter += 1
        # if self.verbose_data and self.verbose_counter % 10 == 0:
        if self.verbose_counter % 10 == 0:
            self.verbose_counter = 0
            verbose = True

        # Compass (Heading, Corrected Wind Dir)
        cwd, degrees = self.compass.sample(compass_values, wind_dir, verbose)

        # Accelerometer (H, T , Wave Dir)
        self.accelerometer_gyro.sample(accelerometer_values, degrees)

        # Tilt
        # ax, ay, az, _, _ = accelerometer_values
        # angle, orientation, c_orientation = self.calculate_tilt(ax,ay,az,degrees)
        
        # if verbose:
        #    print("Heading:", round(degrees, 2), "\tWin Dir:", round(cwd, 2),
        #          "\tTilt:", round(angle, 2), "\tOrientation:", round(orientation, 2))

        # self.accelerometer_gyro.wave_h.duty_u16()
        # self.accelerometer_gyro.wave_t.duty_u16()

        self.write_counter += 1
        if self.write_counter % 50 == 0:
            self.write_counter = 0
            self.compass.heading_pin.duty_u16(int((degrees/360)*65535))
            self.compass.wind_dir_pin.duty_u16(int((cwd/360)*65535))
            # print("Heading:", self.heading_pin.duty_u16(), "\tH:", self.accelerometer_gyro.wave_h.duty_u16(),
            #      "\tTilt:", self.inclination_pin.duty_u16(), "\tT:", self.accelerometer_gyro.wave_t.duty_u16())
        
        self.led.off()

    ####
    def compass_calibration(self):
        self.timer.deinit()
        self.compass.calibration()
        self.timer = Timer()
        self.timer.init(mode=Timer.PERIODIC,
                        period=self.SAMPINTERVAL,
                        callback=self.sample)

    def calculate_tilt(self, ax, ay, az, heading):
        self.ax_filtered = self.ax_filtered + self.FC*(ax - self.ax_filtered)
        self.ay_filtered = self.ay_filtered + self.FC*(ay - self.ay_filtered)
        self.az_filtered = self.az_filtered + self.FC*(az - self.az_filtered)

        angle = angle_short(self.ax_filtered,
                            self.ay_filtered,
                            self.az_filtered)

        orientation = inclination_angle(ax, az)
        heading = math.radians(heading)
        c_orientation = math.degrees(heading + orientation) % 360
        orientation = math.degrees(orientation) % 360

        return angle, orientation, c_orientation

    def change_verbose(self):
        self.verbose_data = not self.verbose_data
