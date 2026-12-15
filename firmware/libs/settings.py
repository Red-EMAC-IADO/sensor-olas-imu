# EMAC IMU 1.75
# Carga de la configuración (config.py en la raíz de la Pico).
# Si config.py falta, o le falta un parámetro, o tiene un valor fuera de
# rango, se usa el valor por defecto y se avisa por consola.

DEFAULTS = {
    # 1. General
    'SAMPLE_INTERVAL_MS': 20, 'STARTUP_TEST_S': 5, 'STARTUP_SETTLE_S': 30,
    'GYRO_BIAS_SAVE': False, 'GYRO_STILL_DPS': 2.0, 'GYRO_BIAS_UPDATE_MIN': 60,
    'WATCHDOG_ENABLE': False, 'WATCHDOG_TIMEOUT_MS': 8000, 'SIM_MODE': False,
    # 2. Estadísticos
    'STATS_PERIOD_S': 590, 'STATS_MAX_LOST_PCT': 1.0, 'MIN_WAVE_HEIGHT_M': 0.10, 'MAX_WAVE_HEIGHT_M': 10.0,
    'MIN_WAVE_PERIOD_S': 1.0, 'MAX_WAVE_PERIOD_S': 40.0, 'WAVE_HEIGHT_CORR': 1.20,
    'WAVE_BUFFER': 50, 'MIN_WAVES_FOR_STATS': 17, 'DHPF_COEF': 0.993, 'MOVING_AVG_N': 10,
    # 3. Salidas analógicas
    'TYPE_AN_OUT': 1, 'DIR_OUT_SOURCE': 0, 'H_FULL_SCALE_M': 10.0, 'T_FULL_SCALE_S': 50.0,
    'HEADING_OUT_PERIOD_MS': 1000,
    # 4. Salidas digitales
    'SEND_HT': True, 'SEND_WSTS': True, 'SEND_WDIR': True, 'SEND_WSPC': True,
    'SEND_STAT': True, 'STATUS_PERIOD_MIN': 60,
    'USB_PRINT': True, 'UART_ENABLE': True, 'UART_BAUD': 9600,
    'UART_MODE': 'FULL', 'MESH_ID': 'EMAC01', 'MESH_EVERY_N': 1,
    'SD_ENABLE': True, 'SD_LOG_HT': True, 'SD_LOG_STATS': True,
    # 5. Wi-Fi
    'WIFI_ENABLE': False, 'WIFI_SSID': '', 'WIFI_PASSWORD': '', 'WIFI_COUNTRY': 'AR',
    'WIFI_PROTOCOL': 'UDP', 'WIFI_POWER_MODE': 'PERFORMANCE', 'WIFI_SERVER': '', 'WIFI_PORT': 5005, 'WIFI_STATION_ID': 'EMAC01',
    'WIFI_RETRY_S': 30, 'WIFI_QUEUE_MAX': 50,
    # 6. Compás y veleta
    'MAGDEC': 0.0, 'HEADING_FROM_AHRS': True, 'COMPASS_FC': 0.01, 'HEADING_TAU_S': 10.0,
    'WIND_ADC_FULL_SCALE': 50000, 'WIND_OFFSET_DEG': 0.0,
    # 7. Montaje y calibración
    'ACC_MAP': ((2, -1), (0, -1), (1, 1)), 'MAG_MAP': ((2, 1), (0, -1), (1, -1)),
    'ACC_OFFSET': (-0.05, 0.02, 0.05), 'MPU_DLPF': 5,
    'GLITCH_FILTER': True, 'GLITCH_ACC_G': 0.5, 'GLITCH_GYRO_DPS': 100.0, 'GLITCH_MAG_FRAC': 0.3,
    # 8. AHRS
    'AHRS_KP': 0.05, 'AHRS_KI': 0.005, 'AHRS_KM': 0.5,
    # 9. Espectro
    'SPEC_FMIN': 0.05, 'SPEC_FMAX': 0.80, 'SPEC_NFFT': 256, 'SPEC_WARMUP_S': 60,
    'SPEC_FLO_FACTOR': 0.5, 'HM0_CORR': 1.0, 'DIR_MIN_HM0': 0.05, 'DIR_MIN_R1': 0.30,
}

# Rangos válidos (mín, máx) o conjunto de opciones
RANGES = {
    'SAMPLE_INTERVAL_MS': (10, 100), 'STARTUP_TEST_S': (0, 30), 'STARTUP_SETTLE_S': (10, 120),
    'GYRO_STILL_DPS': (0.5, 10), 'GYRO_BIAS_UPDATE_MIN': (0, 1440),
    'WATCHDOG_TIMEOUT_MS': (1000, 8388),
    'STATS_PERIOD_S': (60, 3600), 'STATUS_PERIOD_MIN': (1, 1440), 'STATS_MAX_LOST_PCT': (0.0, 100.0), 'MIN_WAVE_HEIGHT_M': (0.0, 5.0), 'MAX_WAVE_HEIGHT_M': (0.5, 30.0),
    'MIN_WAVE_PERIOD_S': (0.5, 10.0), 'MAX_WAVE_PERIOD_S': (5.0, 60.0), 'WAVE_HEIGHT_CORR': (0.5, 2.0),
    'WAVE_BUFFER': (10, 300), 'MIN_WAVES_FOR_STATS': (3, 300), 'DHPF_COEF': (0.95, 0.9999),
    'MOVING_AVG_N': (1, 50),
    'TYPE_AN_OUT': (0, 1, 2, 3, 4), 'DIR_OUT_SOURCE': (0, 1),
    'H_FULL_SCALE_M': (1.0, 50.0), 'T_FULL_SCALE_S': (5.0, 100.0), 'HEADING_OUT_PERIOD_MS': (20, 60000),
    'UART_BAUD': (1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200),
    'UART_MODE': ('FULL', 'MESH'), 'MESH_EVERY_N': (1, 144),
    'WIFI_PROTOCOL': ('UDP', 'TCP'), 'WIFI_POWER_MODE': ('PERFORMANCE', 'POWERSAVE', 'NONE'), 'WIFI_PORT': (1, 65535), 'WIFI_RETRY_S': (5, 3600),
    'WIFI_QUEUE_MAX': (1, 500),
    'MAGDEC': (-180.0, 180.0), 'COMPASS_FC': (0.0001, 1.0), 'HEADING_TAU_S': (0.0, 600.0),
    'GLITCH_ACC_G': (0.2, 2.0), 'GLITCH_GYRO_DPS': (30.0, 500.0), 'GLITCH_MAG_FRAC': (0.1, 1.0), 'WIND_ADC_FULL_SCALE': (1000, 65535),
    'WIND_OFFSET_DEG': (-360.0, 360.0), 'MPU_DLPF': (0, 1, 2, 3, 4, 5, 6),
    'AHRS_KP': (0.0, 5.0), 'AHRS_KI': (0.0, 1.0), 'AHRS_KM': (0.0, 5.0),
    'SPEC_FMIN': (0.01, 0.5), 'SPEC_FMAX': (0.2, 2.4), 'SPEC_NFFT': (64, 128, 256, 512),
    'SPEC_WARMUP_S': (0, 600), 'SPEC_FLO_FACTOR': (0.0, 0.9), 'HM0_CORR': (0.3, 3.0),
    'DIR_MIN_HM0': (0.0, 2.0), 'DIR_MIN_R1': (0.0, 1.0),
}


class Settings:
    pass


def _valid(name, v, d):
    if isinstance(d, bool):
        return isinstance(v, bool)
    if isinstance(d, int):
        if isinstance(v, bool) or not isinstance(v, int):
            return False
    elif isinstance(d, float):
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return False
    elif isinstance(d, str):
        if not isinstance(v, str):
            return False
    elif isinstance(d, tuple):
        try:
            if name in ('ACC_MAP', 'MAG_MAP'):
                return (len(v) == 3 and sorted([a for a, _ in v]) == [0, 1, 2]
                        and all(sg in (1, -1) for _, sg in v))
            return len(v) == len(d) and all(isinstance(x, (int, float)) for x in v)
        except Exception:
            return False
    r = RANGES.get(name)
    if r is None:
        return True
    if len(r) == 2 and not isinstance(r[0], str):
        return r[0] <= v <= r[1]
    return v in r


def load():
    cfg = Settings()
    warnings = []
    try:
        import config as user
    except ImportError:
        user = None
        warnings.append("No se encontró config.py: se usan los valores por defecto")
    except Exception as e:
        user = None
        warnings.append("Error en config.py ({}): se usan los valores por defecto".format(e))
    for name in DEFAULTS:
        d = DEFAULTS[name]
        if user is not None and hasattr(user, name):
            v = getattr(user, name)
            if isinstance(d, float) and isinstance(v, int) and not isinstance(v, bool):
                v = float(v)
            if not _valid(name, v, d):
                warnings.append("{} = {!r} no es válido: se usa {!r}".format(name, v, d))
                v = d
        else:
            v = d
            if user is not None:
                warnings.append("Falta {} en config.py: se usa {!r}".format(name, d))
        setattr(cfg, name, v)
    # Coherencias
    if cfg.MIN_WAVES_FOR_STATS > cfg.WAVE_BUFFER:
        warnings.append("MIN_WAVES_FOR_STATS > WAVE_BUFFER: se usa WAVE_BUFFER")
        cfg.MIN_WAVES_FOR_STATS = cfg.WAVE_BUFFER
    if cfg.SPEC_FMAX <= cfg.SPEC_FMIN:
        warnings.append("SPEC_FMAX <= SPEC_FMIN: se usan 0.05 / 0.80")
        cfg.SPEC_FMIN, cfg.SPEC_FMAX = 0.05, 0.80
    cfg.warnings = warnings
    return cfg


def show(cfg):
    print("---- Configuración en uso (config.py) ----")
    for name in DEFAULTS:
        v = getattr(cfg, name)
        if name == 'WIFI_PASSWORD' and v:
            v = '***'
        print("{:22s} = {!r}".format(name, v))
    for w in cfg.warnings:
        print("AVISO:", w)
    print("-------------------------------------------")


cfg = load()
