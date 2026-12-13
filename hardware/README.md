# Placa del sensor (KiCad)

| Carpeta | Placa | Estado |
|---|---|---|
| [`IMU_v2/`](IMU_v2) | Pico + MPU-6050 + QMC5883L + microSD + borneras Phoenix | **Actual** (firmware 1.4 en adelante) |
| [`IMU_v1/`](IMU_v1) | Primera versión, sin microSD | Histórica |

Cada carpeta es un proyecto de KiCad completo con sus bibliotecas propias en
`lib/` (huellas y modelos 3D en STEP). Abrir el archivo `.kicad_pro`.

`IMU_v2_00.png` e `IMU_v2_01.png` son vistas de la placa armada.

Diagramas de pines: [`pico-pinout.svg`](pico-pinout.svg),
[`pico2w-pinout.svg`](pico2w-pinout.svg).

No se suben los respaldos automáticos de KiCad (`*-backups/`) ni la caché
`fp-info-cache`.
