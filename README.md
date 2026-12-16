# IMU-3070-DA · Sensor inercial de oleaje y compás

Sensor de olas de la **Red EMAC-IADO** (Estaciones de Monitoreo Ambiental Costero,
Instituto Argentino de Oceanografía, CONICET-UNS). Mide altura, período y
dirección de las olas, el rumbo de la boya y corrige la dirección del viento
con ese rumbo. Se conecta al datalogger EMAC por salidas analógicas y por
puerto serie.

Este repositorio junta **todo el desarrollo** del sensor: firmware, placa
(KiCad), servidor de datos, pruebas y manuales.

| | |
|---|---|
| Microcontrolador | Raspberry Pi Pico / Pico W / Pico 2 W (MicroPython) |
| Sensores | MPU-6050 (acelerómetro y giróscopo), QMC5883L (compás) |
| Muestreo | 50 Hz |
| Versión actual | **1.7** (diciembre 2026) |
| Placa actual | IMU v2 |

## Carpetas

| Carpeta | Contenido |
|---|---|
| [`firmware/`](firmware) | Lo que se copia a la raíz de la Pico: `main.py`, `config.py` y `libs/` |
| [`server/`](server) | Programa receptor de datos por Wi-Fi (UDP/TCP) para la PC o un servidor |
| [`visor_lora/`](visor_lora) | Visor de olas por LoRa Meshtastic: recibe los mensajes de las boyas y los muestra en un mapa web |
| [`tests/`](tests) | Simulador de oleaje y pruebas que corren en la PC con el firmware sin modificar |
| [`hardware/`](hardware) | Proyectos KiCad de la placa (IMU v1 e IMU v2) y diagramas de pines |
| [`docs/`](docs) | Manual de usuario del firmware y notas técnicas |
| [`docs/manuales/`](docs/manuales) | Hoja de datos y manual del equipo (IMU-3070-DA) |
| [`docs/datasheets/`](docs/datasheets) | Hojas de datos de los componentes |

## Versiones

Cada versión del firmware está marcada con una etiqueta Git (`v1.3`, `v1.4`, …)
y tiene su lista de cambios en [CHANGELOG.md](CHANGELOG.md) y en
[Releases](../../releases). Para bajar una versión en particular:

```bash
git checkout v1.4
```

## Instalar el firmware

Copiar el contenido de `firmware/` a la raíz de la Pico (con Thonny o
`mpremote`). El paso a paso completo, la calibración del compás y la
verificación en banco están en
[docs/MANUAL_USUARIO_1.75.txt](docs/MANUAL_USUARIO_1.75.txt).

> La calibración del compás (`compass_config.bin`, `compass_cal15.bin`) es
> propia de cada placa y **no se sube al repositorio**. Tampoco se suben
> claves de Wi-Fi ni direcciones de servidores: en `config.py` quedan valores
> de ejemplo.

## Pruebas

Corren solas en cada pull request (GitHub Actions, ver
[`.github/workflows/pruebas.yml`](.github/workflows/pruebas.yml)). Para
correrlas en la PC (requiere Python 3 y numpy):

```bash
python3 tests/test_config.py firmware      # respeta config.py
python3 tests/test_robustez.py firmware    # fallas de I2C, SD y muestreo
python3 tests/test_estado.py firmware      # $STAT, memoria, SD, arranque sin sensores
python3 tests/compare_hs.py firmware       # altura y períodos contra el mar simulado
git archive v1.4 firmware | tar -x -C /tmp/fw14 && \
python3 tests/compare.py /tmp/fw14/firmware firmware   # dirección: 1.4 contra la actual
```

## Validación

La altura significativa por cruce por cero (firmware 1.3/1.4, boya EMAC V3.0,
Golfo San Matías) fue validada contra WAVERYS: RMSE 0,08 m, R 0,91
(Nogueira, Vitale et al., *HardwareX* 22 (2025) e00657). La dirección y los
parámetros espectrales de 1.5 en adelante están probados en simulación y en
banco.

## Licencia

[GNU GPL v3](LICENSE). © Alejandro J. Vitale – IADO (CONICET-UNS).

Contacto: <https://emac.iado-conicet.gob.ar/>
