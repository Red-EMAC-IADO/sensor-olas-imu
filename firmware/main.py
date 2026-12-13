# RB PICO 1 (No Pico W)
# EMAC IMU 1.5 (beta IA) - Diciembre 2026
# Board Orientation:  Magnetic Sensor Foward, Y axis UP
#
# Comandos por consola (USB):
#   CC  calibración del compás (30 s girando el sensor)
#   DA  debug acelerómetro ($RAW, ahora incluye Arriba/Norte/Este)
#   DC  debug compás
#   DO  debug orientación ($ORI: rumbo, cabeceo, rolido, inclinación, aUp, aN, aE)
#   BT  benchmark: tiempo de cada muestreo (debe quedar bien por debajo de 20000 us)

import sys
import select
from time import sleep_ms
from libs.imu import IMU


def main() -> None:
    imu = IMU()

    # Entrada no bloqueante: el lazo principal queda libre para el cálculo
    # espectral (FFT), que no conviene hacer dentro de la interrupción.
    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    line = ""
    while True:
        imu.service()
        while poll.poll(0):
            ch = sys.stdin.read(1)
            if ch in ("\n", "\r"):
                cmd = line.strip().upper()
                line = ""
                if cmd == 'CC':
                    imu.compass_calibration()
                elif cmd == 'DA':
                    imu.accelerometer_gyro.change_debug()
                elif cmd == 'DC':
                    imu.compass.change_debug()
                elif cmd == 'DO':
                    imu.change_orientation_debug()
                elif cmd == 'BT':
                    imu.change_bench()
            else:
                line += ch
        sleep_ms(5)


if __name__ == '__main__':
    main()
