# Configuración del visor de olas por LoRa (visor_lora.py).
# Si borrás una línea, se usa el valor por defecto. Las carpetas relativas
# quedan junto a visor_lora.py.

# --- Conexión con el nodo Meshtastic receptor ---------------------------------
# Puerto serie del Heltec receptor. "" = buscarlo solo (si hay uno solo por USB).
# Ejemplos: "/dev/ttyACM0" (Linux), "COM5" (Windows).
SERIAL_PORT = ""
# Si el nodo receptor está en la red Wi-Fi, su IP (y entonces no se usa el USB).
TCP_HOST = ""

# --- Qué mensajes se guardan -----------------------------------------------------
# Solo los que empiezan con alguno de estos textos (MESH_ID de cada boya).
PREFIXES = ["EMAC"]

# --- Archivos -------------------------------------------------------------------
# <DATA_DIR>/<ID boya>/datos/<FILE_PREFIX>AAAA-MM.txt  (igual que el servidor Wi-Fi)
DATA_DIR = "equipos"
DATA_SUBDIR = "datos"
FILE_PREFIX = "LORA_"
TIMESTAMP_UTC = True
# Datos de la simulación (--simular), separados de los reales.
SIM_DATA_DIR = "equipos_simulacion"

# --- Página web -------------------------------------------------------------------
# 0.0.0.0 = la página también se ve desde otros equipos de la red (celular).
# "127.0.0.1" = solo desde esta PC.
HTTP_HOST = "0.0.0.0"
HTTP_PORT = 8080
HISTORY_DAYS = 7          # días de historial en el mapa y los gráficos
STALE_MIN = 30            # minutos sin datos para mostrar la boya en gris

# --- Mapa ---------------------------------------------------------------------------
TILE_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"
# Copia local de los mapas ya vistos: la zona que se miró con Internet queda
# disponible sin Internet (por ejemplo, a bordo).
TILE_CACHE = "~/.cache/visor_lora/mosaicos"
MAP_CENTER = [-38.98, -61.75]   # lat, lon al abrir la página
MAP_ZOOM = 9

# --- Simulación -----------------------------------------------------------------
SIM_PERIOD_S = 5          # segundos entre mensajes inventados
