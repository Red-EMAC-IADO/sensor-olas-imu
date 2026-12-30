# =============================================================================
#  EMAC IMU 1.75 - ARCHIVO DE CONFIGURACIÓN
# =============================================================================
#
#  Acá están TODOS los parámetros que cambian el comportamiento del sensor.
#  Para cambiar algo no hace falta tocar el código: se edita este archivo, se
#  guarda en la Pico (Thonny) y se reinicia la placa.
#
#  Reglas:
#   - Es un archivo Python: respetar mayúsculas, comas, comillas y True/False.
#   - Si un parámetro se borra o se escribe mal, el firmware usa el valor por
#     defecto (el que figura acá) y lo avisa por consola al arrancar.
#   - Con el comando de consola  CF  se imprime la configuración en uso.
#   - Los pines (pinout) NO se configuran acá: son fijos del hardware.
#   - Registrar siempre la configuración usada junto con los datos de campo.
#
# =============================================================================


# -----------------------------------------------------------------------------
# 1. FUNCIONAMIENTO GENERAL
# -----------------------------------------------------------------------------

# Intervalo de muestreo [ms]. Toda la cadena de cálculo está ajustada para
# 20 ms (50 Hz): los filtros pasa-altos (DHPF_COEF), la banda espectral y el
# diezmado dependen de este valor.
# Opciones: 20 (recomendado). Otros valores solo para pruebas.
SAMPLE_INTERVAL_MS = 20

# Duración de la prueba de salidas al encender [s]. Todas las salidas
# analógicas van a fondo de escala (3,3 V) y el LED queda prendido durante
# este tiempo, para verificar el conexionado desde el datalogger.
# Opciones: 0 (sin prueba) a 30.  Valor de 1.4: 5.
STARTUP_TEST_S = 5

# Tiempo de estabilización al arrancar [s]. Durante este período no se
# detectan olas y se estima el bias (deriva) del giróscopo. La boya puede
# estar flotando: el promedio de la rotación de las olas es casi cero.
# Opciones: 10 a 120.  Valor de 1.4: 30.
STARTUP_SETTLE_S = 30

# Error de cero (bias) del giróscopo guardado en la flash: gyro_bias.json.
#  - Al arrancar se carga el último valor guardado (si existe).
#  - Durante STARTUP_SETTLE_S se mide cuánto se mueve el giróscopo. Si está
#    tranquilo (desvío < GYRO_STILL_DPS) se usa el promedio medido y se guarda.
#    Si está movido (boya arrancando con olas) se mantiene el valor guardado.
#    Sin archivo guardado se usa siempre el promedio, como en 1.4.
#  - En operación, el filtro de orientación sigue estimando el error que
#    queda; cada GYRO_BIAS_UPDATE_MIN minutos se suma al valor y se guarda.
# GYRO_BIAS_SAVE: True / False (False = se calibra solo al arrancar, como 1.4).
#   Por defecto False hasta terminar de probarlo en tierra. Con False no se lee
#   ni se escribe gyro_bias.json y las otras dos opciones no se usan.
# GYRO_STILL_DPS: 0.5 a 10 [°/s]. Placa quieta en banco ~0,1; boya con olas > 5.
# GYRO_BIAS_UPDATE_MIN: 0 a 1440 [min]. 0 = no actualizar en operación.
#   Cada actualización escribe la flash (~50 ms): no conviene menos de 30.
GYRO_BIAS_SAVE = False
GYRO_STILL_DPS = 2.0
GYRO_BIAS_UPDATE_MIN = 60

# Watchdog: reinicia la placa si el programa se cuelga. Recomendado en campo.
# Opciones: True / False.  WATCHDOG_TIMEOUT_MS: 1000 a 8388 (máximo de la Pico).
WATCHDOG_ENABLE = False
WATCHDOG_TIMEOUT_MS = 8000

# Modo simulación de banco: suma una ola sintética de 10 s a la aceleración
# usada por el cruce por cero, para probar la cadena sin mover el sensor.
# Opciones: True / False.  NUNCA dejarlo en True en campo.
SIM_MODE = False


# -----------------------------------------------------------------------------
# 2. ESTADÍSTICOS DE OLEAJE
# -----------------------------------------------------------------------------

# Período de cálculo de los estadísticos [s]: cada cuánto se emiten $WSTS,
# $WDIR y $WSPC y se actualizan las salidas analógicas de altura, período y
# dirección. Para el análisis espectral conviene al menos 290 s (ver nota).
# Opciones: cualquier valor entre 120 y 3600. Valores típicos de 1.4:
# 120, 290, 590 (por defecto), 1190, 1790.
# Nota: el espectro usa segmentos de unos 51 s con solapamiento al 50 %; con
# 590 s se promedian unos 21 segmentos. Con menos de 4 (períodos < ~150 s) la
# calidad Q = 3 y las salidas espectrales caen al cruce por cero.
STATS_PERIOD_S = 590

# Descarte de estadísticos con muestras perdidas [%]. Si en un período se
# perdió más que este porcentaje de las muestras esperadas (huecos en el
# muestreo, errores de I2C, errores dentro del muestreo, calibración del
# compás con CC), los estadísticos de ese período NO se publican ($WSTS,
# $WDIR, $WSPC) y las salidas analógicas de altura, período y dirección no se
# actualizan. Se avisa por consola ("# ESTADÍSTICO DESCARTADO") y se cuenta
# (comando CF).
# Opciones: 0 a 100.  0 = descartar ante cualquier pérdida;  100 = nunca.
STATS_MAX_LOST_PCT = 1.0

# Límites de aceptación, en metros y segundos.  Valores de 1.4: 0,1/10/1/40.
#  - Cada ola (cruce por cero): fuera de rango se descarta (no sale en $HT ni
#    entra en los estadísticos).
#  - Estadísticos del período (H1/3 y T1/3; Hm0, Tp y Tm02): si la altura o el
#    período están fuera de rango no se consideran bien determinados y se
#    anulan: altura, período y dirección en 0, en consola, SD, UART, Wi-Fi y
#    salidas analógicas. Con la boya en reposo da todo 0.
MIN_WAVE_HEIGHT_M = 0.10
MAX_WAVE_HEIGHT_M = 10.0
MIN_WAVE_PERIOD_S = 1.0
MAX_WAVE_PERIOD_S = 40.0

# Factor de compensación hidrodinámica de la altura por cruce por cero.
# Multiplica cada altura de ola (H, H1/3, H1/10, Hmax).
# Opciones: 1.0 (sin corrección) a 1.5.  Valor de 1.4: 1.20 (con DHPF_COEF
# 0.993, validado en campo en el paper). Con DHPF_COEF 0.9958 (desde 14/12/2026)
# baja a 1.08: en simulación H1/3 pasa de 13 % a 9 % de error RMS. Si volvés
# DHPF_COEF a 0.993, volvé también este factor a 1.20.
WAVE_HEIGHT_CORR = 1.08

# Máximo de olas guardadas por período para los estadísticos por cruce por
# cero (se conservan las últimas). Más olas = más memoria.
# Opciones: 20 a 200.  Valor de 1.4: 50.
WAVE_BUFFER = 50

# Mínimo de olas válidas en el período para calcular los estadísticos por
# cruce por cero; con menos se informan en 0.
# Opciones: 3 a WAVE_BUFFER.  Valor de 1.4: 17 (un tercio de 50).
MIN_WAVES_FOR_STATS = 17

# Coeficiente de los filtros pasa-altos digitales del cruce por cero
# (aceleración -> velocidad -> posición), a 20 ms. Más cerca de 1 = deja pasar
# olas más largas pero deriva más.  fc ~ (1 - coef) * 50 / (2 pi) Hz.
# Opciones: 0.990 a 0.998.  Valor de 1.4: 0.993 (fc ~ 0,056 Hz, ~18 s).
# Desde 14/12/2026: 0.9958 (fc ~ 0,033 Hz, ~30 s), mide mejor olas de 8-12 s.
# Va junto con WAVE_HEIGHT_CORR = 1.08.
DHPF_COEF = 0.9958

# Largo de la media móvil aplicada a la aceleración del cruce por cero.
# Opciones: 1 (sin media) a 20.  Valor de 1.4: 10.
MOVING_AVG_N = 10


# -----------------------------------------------------------------------------
# 3. SALIDAS ANALÓGICAS (0-3,3 V)
# -----------------------------------------------------------------------------

# Qué altura y período salen por OUT3 (altura) y OUT4 (período):
#   0 = media con filtrado por desvío (cruce por cero)
#   1 = H1/3 y T1/3 (cruce por cero)                      <- 1.4 / por defecto
#   2 = H1/10 y T1/10 (cruce por cero)
#   3 = Hm0 y Tp espectrales
#   4 = Hm0 y Tm02 espectrales
# Con 3 o 4, si el espectro no es válido (Q = 3) se usa la opción 1.
TYPE_AN_OUT = 3

# Qué dirección sale por OUT2:
#   0 = dirección de pico espectral Dp (si la calidad Q = 0; si no, la del 1/3)
#   1 = dirección del tercio de olas más altas (por ola, covarianza)
DIR_OUT_SOURCE = 0

# Fondo de escala de las salidas analógicas: valor que corresponde a 3,3 V.
# Si se cambian, actualizar las ecuaciones del datalogger.
# Altura: 10 m (1.4) o 5 m.  Período: 50 s (1.4).
H_FULL_SCALE_M = 10.0
T_FULL_SCALE_S = 50.0

# Cada cuánto se actualizan las salidas de rumbo (OUT0) y viento corregido
# (OUT1) [ms]. Opciones: 100 a 10000.  Valor de 1.4: 1000.
HEADING_OUT_PERIOD_MS = 1000


# -----------------------------------------------------------------------------
# 4. SALIDAS DIGITALES: CONSOLA USB, UART Y TARJETA SD
# -----------------------------------------------------------------------------

# Tramas que se emiten (por consola USB, UART y Wi-Fi si está activo):
#   $HT   una línea por cada ola detectada
#   $WSTS estadísticos por cruce por cero (formato de 1.4, direcciones absolutas)
#   $WDIR dirección espectral y calidad
#   $WSPC altura y períodos espectrales (Hm0, Tp, Tm01, Tm02, Te)
#   $STAT estado del equipo (1.7): causa del último reinicio, sensores
#         presentes, errores, memoria libre, tiempos y temperatura
# Opciones: True / False para cada una.
SEND_HT = True
SEND_WSTS = True
SEND_WDIR = True
SEND_WSPC = True
SEND_STAT = True

# Cada cuánto se emite $STAT [min]. La primera sale al terminar la
# estabilización del arranque (sirve para registrar cada reinicio).
# Opciones: 1 a 1440.
STATUS_PERIOD_MIN = 60

# Imprimir las tramas por la consola USB (Thonny).  True / False.
USB_PRINT = True

# Puerto serie UART (TTL 3,3 V, pines GP8 TX / GP9 RX).
# UART_BAUD: 1200, 2400, 4800, 9600 (1.4), 19200, 38400, 57600, 115200.
UART_ENABLE = True
UART_BAUD = 9600

# Qué sale por la UART:
#   'FULL'  todas las tramas, como en 1.7 ($HT, $WSTS, $WDIR, $WSPC, $STAT).
#   'MESH'  SOLO una línea corta por período, para un nodo LoRa Meshtastic
#           (Heltec en modo Serial TEXTMSG), que la reenvía como mensaje de
#           texto. Ejemplo:
#           EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245
#           Dir = de dónde vienen las olas [°]; "--" = no disponible.
#           Nada más: ni aviso de encendido ni $STAT. Un período descartado
#           (muestras perdidas) no manda nada; el número # salta solo si se
#           pierde un mensaje en el aire.
# Opciones: 'FULL' / 'MESH'.  USB, SD y Wi-Fi no cambian.
UART_MODE = 'MESH'

# Nombre de la boya en los mensajes MESH (hasta 16 caracteres).
MESH_ID = 'EMAC01'

# En modo MESH, mandar un mensaje cada N períodos de estadísticos
# (1 = cada ~10 min, 3 = cada ~30 min).  Opciones: 1 a 144.
MESH_EVERY_N = 1

# Registro en tarjeta microSD.
#   SD_LOG_HT:    olas individuales en HT-data-xxx.txt (como 1.4)
#   SD_LOG_STATS: $WSTS, $WDIR, $WSPC y $STAT en WS-data-xxx.txt
# Cada arranque crea un par de archivos nuevo, con el número siguiente al más
# alto que haya en la tarjeta. Si la tarjeta falla en medio de la operación,
# las líneas quedan en espera (hasta 200) y se intenta remontarla cada 60 s.
# Opciones: True / False.  Si no hay tarjeta, se sigue funcionando sin SD.
SD_ENABLE = True
SD_LOG_HT = True
SD_LOG_STATS = True


# -----------------------------------------------------------------------------
# 5. TRANSMISIÓN POR WI-FI  (solo con Raspberry Pi Pico W / Pico 2 W)
# -----------------------------------------------------------------------------
# Con una Pico sin "W" no hay radio: aunque se active, el firmware avisa por
# consola y sigue funcionando sin Wi-Fi. Las tramas que salen por Wi-Fi son
# las mismas que se habilitan en la sección 4 (SEND_...).
# La transmisión se hace desde el lazo principal, sin afectar el muestreo.

# Activar Wi-Fi.  True / False.
WIFI_ENABLE = False

# Red a la que se conecta (modo estación).
WIFI_SSID = "mi_red"
WIFI_PASSWORD = "mi_clave"

# Código de país para la radio (canales permitidos).  "AR" = Argentina.
WIFI_COUNTRY = "AR"

# Protocolo de envío:
#   "UDP" = cada trama es un datagrama (simple, sin conexión; recomendado)
#   "TCP" = conexión persistente a un servidor; se reconecta si se corta
WIFI_PROTOCOL = "UDP"

# Destino: IP (o nombre) y puerto del equipo que recibe los datos.
# Para pruebas en la PC:  nc -ul 5005   (UDP)   o   nc -l 5005   (TCP)
WIFI_SERVER = "192.168.1.100"
WIFI_PORT = 5005

# Identificador de la estación: se antepone a cada trama ("EMAC01 $WSTS ...")
# para distinguir varios sensores en un mismo servidor. "" = sin prefijo.
WIFI_STATION_ID = "EMAC01"

# Modo de ahorro de energía de la radio (wlan.config(pm=...)).
#   "PERFORMANCE" = por defecto de MicroPython en la Pico W. La radio se duerme
#                   sola ~200 ms después de la última transmisión y se despierta
#                   para escuchar al router. Buen equilibrio consumo/respuesta.
#   "POWERSAVE"   = ahorro más agresivo: consume menos, pero tarda más en
#                   responder y en reconectar. Alcanza para este uso, porque
#                   solo se mandan tramas cada tanto (una por ola y una por
#                   período de estadísticos).
#   "NONE"        = sin ahorro: radio siempre despierta. Mínima latencia y
#                   máximo consumo. Solo para pruebas o si hay cortes de enlace.
WIFI_POWER_MODE = "PERFORMANCE"

# Cada cuánto reintentar la conexión si se pierde [s].  10 a 600.
WIFI_RETRY_S = 30

# Máximo de tramas en espera si no hay conexión (las más viejas se descartan).
# 10 a 200.
WIFI_QUEUE_MAX = 50


# -----------------------------------------------------------------------------
# 6. COMPÁS, RUMBO Y VELETA
# -----------------------------------------------------------------------------

# Declinación magnética del lugar [°], positiva al Este. Se suma al rumbo y a
# todas las direcciones de ola, que quedan referidas al norte geográfico.
# 0 = todo referido al norte magnético (como 1.4).
# Valor del lugar y año: calculadora de declinación de NOAA (modelo WMM).
MAGDEC = 0.0

# Origen del rumbo de la boya (OUT0 y corrección del viento):
#   True  = AHRS: compensado por inclinación (recomendado, 1.5+)
#   False = cálculo de 1.4: compás filtrado, sin compensación de inclinación
HEADING_FROM_AHRS = True

# Coeficiente del filtro pasa-bajos del compás (solo se usa si
# HEADING_FROM_AHRS = False y en el debug DC).  0.005 a 0.1.  1.4: 0.01.
COMPASS_FC = 0.01

# Suavizado del rumbo de SALIDA [s] (OUT0, corrección del viento, rumbo de
# $WSTS y $WDIR). Es un pasa-bajos de primer orden sobre el ángulo (sin saltos
# en 0/360): después de un giro, el rumbo de salida llega al 63 % del cambio
# en este tiempo y al 95 % en 3 veces este tiempo.
#   0      = sin suavizado (responde al instante)
#   2      = parecido al filtro del compás de 1.4
#   10     = recomendado en boya: absorbe el bamboleo de las olas
#   30-120 = muy lento, solo rumbo medio
# No afecta la medición de olas: el AHRS interno sigue siendo rápido, porque
# para pasar las aceleraciones a Norte/Este necesita el rumbo instantáneo.
HEADING_TAU_S = 10.0

# Veleta: lectura del ADC (read_u16, 65535 = 3,3 V) que corresponde a 360°,
# y corrección de alineación del 0° de la veleta con el FRENTE del sensor [°].
# 1.4: 50000 (aprox. 2,5 V en el ADC = 5 V en la bornera) y 0°.
WIND_ADC_FULL_SCALE = 50000
WIND_OFFSET_DEG = 0.0


# -----------------------------------------------------------------------------
# 7. MONTAJE Y CALIBRACIÓN DE SENSORES
# -----------------------------------------------------------------------------

# Orientación de cada sensor respecto de la boya. Cada fila dice qué eje del
# sensor (0 = x, 1 = y, 2 = z) y con qué signo corresponde a:
#   (FRENTE, DERECHA, ABAJO)
# Verificado en banco el 13/12/2026 con la placa montada como en la boya:
# el MPU6050 tiene su eje Y hacia ABAJO (ay = -1 g en reposo) y el QMC5883L su
# eje Y hacia ARRIBA. Con el mapa anterior de 1.4/1.5, ((2,-1),(0,1),(1,-1)),
# el AHRS veía la placa dada vuelta (inclinación ~130-170°) y salían rumbos que
# derivaban y olas falsas. Si se cambia la placa, verificar con DO.
ACC_MAP = ((2, -1), (0, -1), (1, 1))   # MPU6050:  F=-z, R=-x, D=+y
MAG_MAP = ((2, 1), (0, -1), (1, -1))   # QMC5883L: F=+z, R=-x, D=-y

# Offsets del acelerómetro [g] (x, y, z), propios de cada unidad.
# 1.4: (-0.05, 0.02, 0.05).
ACC_OFFSET = (-0.05, 0.02, 0.05)

# Rechazo de lecturas erróneas (glitches de I2C o golpes): si una muestra
# salta más que estos límites respecto de la anterior, se descarta y se usa la
# anterior. Con el DLPF en 10 Hz una señal real no puede saltar tanto en 20 ms.
# Un glitch sin filtrar produce una "ola" falsa de ~1 m y un salto de rumbo.
# Si se descartan 3 muestras seguidas se acepta la nueva (cambio real).
# El contador de descartes se ve con BT y CF.
#   GLITCH_FILTER:    True / False
#   GLITCH_ACC_G:     salto máximo de aceleración entre muestras [g].  0.2 a 2.
#   GLITCH_GYRO_DPS:  salto máximo de giro entre muestras [°/s].  30 a 500.
#   GLITCH_MAG_FRAC:  salto máximo del compás, en fracción del campo.  0.1 a 1.
GLITCH_FILTER = True
GLITCH_ACC_G = 0.5
GLITCH_GYRO_DPS = 100.0
GLITCH_MAG_FRAC = 0.3

# Filtro pasa-bajos interno del MPU6050 (DLPF):
#   0 = 260 Hz (1.4, deja pasar vibraciones)   1 = 184 Hz   2 = 94 Hz
#   3 = 44 Hz   4 = 21 Hz   5 = 10 Hz (recomendado)   6 = 5 Hz
MPU_DLPF = 5


# -----------------------------------------------------------------------------
# 8. FILTRO DE ACTITUD (AHRS)
# -----------------------------------------------------------------------------
# Corrección lenta del giróscopo con la gravedad (Kp, Ki) y con el compás (Km).
# Valores más altos siguen más rápido pero dejan que las aceleraciones de la
# ola "inclinen" la estimación. Cambiar solo con pruebas.
AHRS_KP = 0.05      # 0.01 a 0.2
AHRS_KI = 0.005     # 0 a 0.02
AHRS_KM = 0.5       # 0.05 a 2


# -----------------------------------------------------------------------------
# 9. ANÁLISIS ESPECTRAL (dirección, altura y períodos espectrales)
# -----------------------------------------------------------------------------

# Banda de frecuencias de las olas [Hz]. FMIN = 0,05 Hz equivale a 20 s y
# FMAX = 0,8 Hz a 1,25 s. Para mar de fondo muy largo bajar SPEC_FMIN
# (con cuidado: el ruido crece como 1/f^4).
SPEC_FMIN = 0.05
SPEC_FMAX = 0.80

# Largo de cada segmento de FFT (muestras a 5 Hz): 128 (25,6 s), 256 (51,2 s,
# recomendado) o 512 (102,4 s, solo con STATS_PERIOD_S >= 1190).
# OJO: 512 se probó en la Pico el 14/12/2026 y perdió 1,1-1,4 % de muestras
# por período (se descartaron los estadísticos): no usar 512 sin revisar antes
# la memoria temporal del FFT.
SPEC_NFFT = 256

# Espera tras el arranque antes de empezar el espectro [s], para que el AHRS
# converja.  30 a 300.
SPEC_WARMUP_S = 60

# Límite inferior de integración de Hm0 y períodos, relativo a la frecuencia
# de pico: flo = max(SPEC_FMIN, SPEC_FLO_FACTOR * fp).  0 a 0.8.
SPEC_FLO_FACTOR = 0.5

# Corrección hidrodinámica de la altura espectral Hm0 (1.0 = ninguna).
# Ajustar solo con una referencia de campo.  0.8 a 1.5.
HM0_CORR = 1.0

# Criterios de calidad (Q) de la dirección espectral:
#   DIR_MIN_HM0: con Hm0 menor, Q = 1 (poca energía) [m]
#   DIR_MIN_R1:  con concentración direccional r1 menor, Q = 2
DIR_MIN_HM0 = 0.05
DIR_MIN_R1 = 0.30
