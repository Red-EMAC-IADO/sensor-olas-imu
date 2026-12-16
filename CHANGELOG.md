# Cambios

Cada versión tiene su etiqueta Git (`vX.Y`).

## Sin publicar
- Visor de olas por LoRa (`visor_lora/`): programa de PC que recibe por un nodo Meshtastic (USB o red) los mensajes `EMAC…` de las boyas, les asocia la posición GPS del nodo, los guarda en `equipos/<ID>/datos/LORA_AAAA-MM.txt` y los muestra en un mapa web (Leaflet + OpenStreetMap) con historial, tabla y CSV; se ve también desde el celular. Modo `--simular` para probarlo sin receptor. Prueba: `tests/test_visor_lora.py` (también en las pruebas automáticas).

## 1.75 (LoRa) · diciembre 2026
- UART en modo MESH (`UART_MODE = 'MESH'`): solo una línea corta con los estadísticos de cada período (`MESH_ID #n H1/3 Hmax T1/3 Tp Dir`), para reenviarla por un nodo LoRa Meshtastic como respaldo. `MESH_ID` y `MESH_EVERY_N` configurables. En 1.75 viene `MESH` en `config.py` (si falta el parámetro, `FULL`).
- Parte de la 1.7 final (la que está en la Pico): `DHPF_COEF` 0.9958 (corte ~30 s), `WAVE_HEIGHT_CORR` 1.08, `TYPE_AN_OUT` 3 y `SIM_MODE` también en el espectro.
- Pruebas: `test_config.py` verifica las dos opciones de la UART. Manual: `MANUAL_USUARIO_1.75.txt` (sección 16: conexión y configuración del Heltec Wireless Tracker).

## 1.7 · diciembre 2026
- Trama de estado `$STAT` al arrancar y cada `STATUS_PERIOD_MIN` (60 min): causa del último reinicio, sensores presentes, errores, memoria libre, tiempos y temperatura.
- Recolección de memoria controlada (cada 1 s) para funcionar meses sin reiniciar.
- SD: los archivos nuevos toman el número siguiente al más alto; si la tarjeta falla, las líneas quedan en espera, se remonta cada 60 s y se escriben en archivos nuevos.
- Arranque degradado: si falta el MPU-6050 o el compás, el equipo arranca con lo que tiene (direcciones en -1) y vuelve a buscar el sensor; al aparecer, se reinicia.
- Tiempo de muestreo en la Pico: máximo ~4,5 ms (antes 18 ms).
- Pruebas: `tests/test_estado.py`. Manual: `MANUAL_USUARIO_1.7.txt`.

## 1.6 · diciembre 2026 (beta)
- Parámetros espectrales Hm0, Tp, Tm01, Tm02 y Te (trama `$WSPC`); `TYPE_AN_OUT` 3 = Hm0/Tp, 4 = Hm0/Tm02.
- Toda la configuración en `config.py`, validada por `libs/settings.py` (cae a valores por defecto con aviso); comando `CF`.
- Wi-Fi opcional para Pico W / Pico 2 W (`libs/wifi_link.py`, UDP/TCP) y servidor receptor (`server/`).
- Rumbo de salida suavizado (`HEADING_TAU_S`), rechazo de saltos (`GLITCH_*`), encabezados de columnas en `DO`/`DA`/`DC`/`BT`.
- Error de cero del giróscopo guardado en flash (`GYRO_BIAS_SAVE`, desactivado por defecto).
- Robustez: watchdog, recuperación de I2C, SD encolada, descarte de períodos con más de 1 % de muestras perdidas. Las salidas analógicas quedan en 0 tras un reinicio.
- Ejes corregidos según el banco (MPU-6050 con Y hacia abajo).
- Pruebas: `test_config.py`, `test_robustez.py`, `compare_hs.py` (Hm0 ±3,7 % RMS en simulación).

## 1.5 · diciembre 2026 (beta)
- Orientación con filtro AHRS Mahony (giróscopo + acelerómetro + compás) y aceleraciones en ejes de Tierra.
- Dirección de olas espectral (Dp, Dm, dispersión; trama `$WDIR`) y por ola (covarianza).
- Error de dirección en simulación: 1.4 ≈ 100° RMS, 1.5 ≈ 3–6°.
- Altura y período sin cambios respecto de 1.4.
- Simulador de oleaje en `tests/` (`compare.py`, `wavesim.py`).

## 1.4 · 2026 (versión de producción)
- Registro en tarjeta microSD (placa IMU v2).
- Versión documentada en la hoja de datos IMU-3070-DA (noviembre 2026).
- Altura y período ola a ola por cruce por cero.

## 1.3
- Versión validada en campo con la boya EMAC V3.0 (Golfo San Matías): Hs contra WAVERYS RMSE 0,08 m, R 0,91.
