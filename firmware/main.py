# Raspberry Pi Pico / Pico W / Pico 2 W (el Wi-Fi solo funciona en las W)
# EMAC IMU 1.75 - Diciembre 2026
# Board Orientation:  Magnetic Sensor Foward, Y axis UP
#
# Comandos por consola (USB):
#   CC  calibración del compás (30 s girando el sensor)
#   DA  debug acelerómetro ($RAW, ahora incluye Arriba/Norte/Este)
#   DC  debug compás
#   DO  debug orientación ($ORI: rumbo AHRS, rumbo de salida, cabeceo, rolido,
#       inclinación, aUp, aN, aE, glitches)
#   BT  benchmark: tiempo de cada muestreo y glitches descartados
#   Cada comando de depuración imprime un encabezado con las columnas al activarse.
#   1.7: trama $STAT con el estado del equipo.
#   1.75 (LoRa): UART_MODE = 'MESH' manda solo los estadísticos por la UART
#   para un nodo LoRa Meshtastic (ver MANUAL_USUARIO_1.75.txt, sección 16).
#   CF  muestra la configuración en uso (config.py) y el estado del Wi-Fi
#
# Toda la configuración está en config.py: no hace falta tocar este código.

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
                elif cmd == 'CF':
                    imu.show_config()
            else:
                line += ch
        sleep_ms(5)


if __name__ == '__main__':
    main()
