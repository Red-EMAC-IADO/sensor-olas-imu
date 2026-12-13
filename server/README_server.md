# EMAC IMU 1.6 – Servidor receptor por Wi-Fi

Programa en Python que queda escuchando las tramas que manda el sensor por
Wi-Fi (firmware 1.6 con `WIFI_ENABLE = True`, solo en Pico W) y las guarda en
**un archivo por mes y por equipo**.

Usa solo la biblioteca estándar de Python 3 (3.6 o más nuevo): no hay que
instalar nada. Funciona en Linux, Windows y macOS.

## Archivos

| Archivo | Para qué |
|---|---|
| `emac_server.py` | El receptor |
| `server_config.py` | Configuración, comentada parámetro por parámetro |
| `simular_sensor.py` | Manda tramas de prueba como si fuera una boya |
| `emac-server.service` | Plantilla para que arranque solo con la máquina (Linux, systemd) |

## Dónde quedan los datos

Una carpeta por equipo (el `WIFI_STATION_ID` del sensor) y, dentro de ella, la
carpeta `datos` con un archivo por mes:

```
server/
└── equipos/                     <- DATA_DIR
    ├── emac_server.log          <- conexiones, errores y resumen horario
    ├── EMAC01/
    │   └── datos/
    │       ├── IMU_2026-12.txt
    │       └── IMU_2027-01.txt
    └── EMAC02/
        └── datos/
            └── IMU_2026-12.txt
```

La carpeta principal se cambia con `DATA_DIR` en `server_config.py`, por ejemplo
`"/home/usuario/emac"`. Las carpetas se crean solas cuando llega la primera
trama de un equipo nuevo, y el archivo nuevo empieza solo al cambiar el mes.

Cada línea es la **fecha y hora de recepción** más la trama tal como la manda
el sensor, separadas por tabulador:

```
2026-12-12T21:19:25Z	$HT	4.6	1	1.23	4.77	153
2026-12-12T21:19:25Z	$WSTS	24.4	1.10	6.1	160	...
2026-12-12T21:19:25Z	$WDIR	24.4	159	161	28.0	...
2026-12-12T21:19:25Z	$WSPC	24.4	1.05	6.4	5.6	...
```

La hora es la del servidor, en UTC por defecto (`TIMESTAMP_UTC`), porque el
sensor no tiene reloj de calendario. El significado de cada campo está en
`README_1.6.md`, sección 4.

El nombre del archivo es `FILE_PREFIX` + año-mes. El prefijo por defecto es
`"IMU_"` (`IMU_2026-12.txt`). Se puede poner otro, por ejemplo `"inercial_datos_"`,
o dejarlo vacío (`""`) para que quede solo `2026-12.txt`.

Opciones en `server_config.py`:
- `FILE_PERIOD = "DAY"`: un archivo por día en lugar de por mes.
- `SPLIT_BY_FRAME = True`: un archivo por tipo de trama (`IMU_2026-12_WSTS.txt`...).
- `SAVE_FRAMES`: qué tramas guardar. Por ejemplo, solo `["$WSTS", "$WSPC"]` si no
  se quieren las olas individuales.
- `SAVE_SENDER_IP = True`: agrega la IP del sensor en cada línea.

## Uso

```
cd "Code/1.6 (beta IA)/server"
python3 emac_server.py
```

Escucha UDP y TCP en el puerto 5005 (`PROTOCOL = "BOTH"`), así que sirve para
cualquiera de los dos `WIFI_PROTOCOL` del sensor. Se detiene con Ctrl+C.

Opciones útiles para pruebas: `--echo` (muestra cada trama), `--port 6000`,
`--data /otra/carpeta`.

### En el sensor (`config.py`, sección 5)

```
WIFI_ENABLE = True
WIFI_SSID = "..."          # la red
WIFI_PASSWORD = "..."
WIFI_SERVER = "192.168.1.100"   # IP de la máquina donde corre emac_server.py
WIFI_PORT = 5005                # igual que LISTEN_PORT
WIFI_STATION_ID = "EMAC01"      # nombre de la carpeta del equipo
```

Conviene que el servidor tenga **IP fija** en la red (reservada en el router).
Si la máquina tiene firewall, hay que abrir el puerto, por ejemplo en Ubuntu o
Mint: `sudo ufw allow 5005`.

### Probar sin la boya

En una terminal: `python3 emac_server.py --echo`. En otra:

```
python3 simular_sensor.py --id EMAC01
python3 simular_sensor.py --id EMAC02 --protocol TCP
```

Tienen que aparecer `equipos/EMAC01/datos/IMU_AAAA-MM.txt` y el de EMAC02.

## Dejarlo corriendo siempre (Linux)

1. Editar `emac-server.service`: poner el usuario en `User=` y la ruta de esta
   carpeta en `WorkingDirectory=` y `ExecStart=`. Si la ruta tiene espacios,
   como "1.6 (beta IA)", conviene copiar la carpeta `server` a una ruta sin
   espacios, por ejemplo `/home/usuario/emac_server/`.
2. Instalar y arrancar:
   ```
   sudo cp emac-server.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable --now emac-server
   ```
3. Ver el estado: `systemctl status emac-server` o `tail -f equipos/emac_server.log`.

Así arranca solo al prender la máquina y se reinicia si se cae.

## Detalles

- Cada trama se escribe y el archivo se cierra enseguida: si se corta la luz no
  se pierde nada de lo ya recibido.
- Si una trama llega sin identificador (`WIFI_STATION_ID = ""`), va a la
  carpeta `SIN_ID`.
- Las líneas que no son tramas válidas se descartan y se anotan en el log.
- Con UDP, si el servidor está apagado, las tramas se pierden. Con TCP el
  sensor guarda hasta `WIFI_QUEUE_MAX` tramas mientras reintenta.
