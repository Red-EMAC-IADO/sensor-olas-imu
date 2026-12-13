# RB PICO 1 (No Pico W)
# Agosto 2024
# Board Orientation:  Magnetic Sensor Foward, Y axis UP 


from libs.imu import IMU


def main() -> None:
    # enable IMU functions
    imu = IMU()
    
    # Debug Console Ready
    while True:
        console_in = input().upper()
        if console_in == 'CC':
            imu.compass_calibration()
        elif console_in == 'DA':
            imu.accelerometer_gyro.change_debug()
        elif console_in == 'DC':
            imu.compass.change_debug()
        # elif console_in == 'V':
        #    imu.change_verbose()


if __name__ == '__main__':
    main()
