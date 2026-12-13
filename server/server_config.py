# =============================================================================
#  EMAC IMU 1.6 - Configuración del SERVIDOR receptor por Wi-Fi
# =============================================================================
# Este archivo lo lee emac_server.py al arrancar. Se edita con cualquier editor
# de texto y se reinicia el servidor para aplicar los cambios.
# Del lado del sensor, la configuración equivalente está en config.py
# (sección 5): WIFI_PROTOCOL, WIFI_SERVER, WIFI_PORT y WIFI_STATION_ID.
# =============================================================================

# -----------------------------------------------------------------------------
# 1. RED
# -----------------------------------------------------------------------------
# Dirección en la que escucha el servidor.
#   "0.0.0.0" = todas las interfaces de red de la máquina (lo normal)
#   "127.0.0.1" = solo la propia máquina (para pruebas)
#   o la IP de una interfaz concreta, p. ej. "192.168.1.100"
LISTEN_HOST = "0.0.0.0"

# Puerto. Tiene que coincidir con WIFI_PORT del sensor.  1024 a 65535.
LISTEN_PORT = 5005

# Protocolos que se escuchan. Tiene que incluir el WIFI_PROTOCOL del sensor.
#   "UDP"  = solo UDP (por defecto en el sensor)
#   "TCP"  = solo TCP
#   "BOTH" = los dos a la vez, en el mismo puerto (sirve para sensores mixtos)
PROTOCOL = "BOTH"

# Tiempo sin datos tras el cual se cierra una conexión TCP inactiva [s].
# El sensor se reconecta solo. 0 = nunca se cierra.  Típico: 1800.
TCP_IDLE_TIMEOUT_S = 1800

# -----------------------------------------------------------------------------
# 2. ARCHIVOS DE DATOS
# -----------------------------------------------------------------------------
# Carpeta principal. Puede ser absoluta ("/home/usuario/emac") o relativa a
# la carpeta de este archivo ("equipos").
# Adentro se crea una carpeta con el nombre de cada equipo (WIFI_STATION_ID
# del sensor) y, dentro de ella, la subcarpeta de datos con los archivos:
#   equipos/EMAC01/datos/IMU_2026-12.txt
#   equipos/EMAC02/datos/IMU_2026-12.txt
DATA_DIR = "equipos"

# Nombre de la subcarpeta de datos dentro de la carpeta de cada equipo.
# "" = los archivos van directo en la carpeta del equipo.
DATA_SUBDIR = "datos"

# Un archivo por mes o uno por día.
#   "MONTH" = IMU_2026-12.txt
#   "DAY"   = IMU_2026-12-12.txt
FILE_PERIOD = "MONTH"

# Prefijo del nombre de archivo, para distinguir estos archivos de otros
# mensuales que haya en la misma carpeta. Va delante del año-mes (o año-mes-día).
#   "IMU_"              -> IMU_2026-12.txt   (por defecto)
#   "inercial_datos_"   -> inercial_datos_2026-12.txt
#   ""                  -> 2026-12.txt
# Solo letras, números, "_", "-" y "."; cualquier otro carácter se cambia por "_".
FILE_PREFIX = "IMU_"

# Separar los tipos de trama en archivos distintos.
#   False = todo en un archivo por mes ($HT, $WSTS, $WDIR, $WSPC mezclados)
#   True  = un archivo por tipo: IMU_2026-12_WSTS.txt, IMU_2026-12_HT.txt...
SPLIT_BY_FRAME = False

# Tramas que se guardan. Las demás se ignoran (se cuentan en el log).
#   Lista vacía [] = guardar todas.
SAVE_FRAMES = ["$HT", "$WSTS", "$WDIR", "$WSPC"]

# Hora con que se marca cada trama al recibirla (el sensor no tiene reloj
# de calendario, así que esta marca es la referencia de fecha y hora).
#   True  = UTC (recomendado para datos oceanográficos)
#   False = hora local de la máquina servidor
TIMESTAMP_UTC = True

# Guardar la IP del sensor en cada línea (útil si hay varios en la red).
#   True / False
SAVE_SENDER_IP = False

# Nombre de carpeta para tramas que llegan sin identificador de equipo
# (sensor con WIFI_STATION_ID = "").
NO_ID_NAME = "SIN_ID"

# -----------------------------------------------------------------------------
# 3. REGISTRO (log) DEL SERVIDOR
# -----------------------------------------------------------------------------
# Archivo de log (conexiones, errores, resumen). Relativo a la carpeta
# principal (DATA_DIR) o absoluto.
# "" = solo por pantalla.
LOG_FILE = "emac_server.log"

# Cada cuánto escribir un resumen de tramas recibidas por equipo [min].
# 0 = nunca.
SUMMARY_EVERY_MIN = 60

# Mostrar cada trama recibida por pantalla (para pruebas).  True / False.
ECHO = False
