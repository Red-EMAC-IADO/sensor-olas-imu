# EMAC IMU 1.6 (beta IA)
# Transmisión de tramas por Wi-Fi (Raspberry Pi Pico W / Pico 2 W).
#
# - Se configura en config.py (sección 5). Desactivado por defecto.
# - En una Pico sin radio (sin "W") el módulo `network` no existe: se avisa
#   por consola y el resto del firmware sigue igual.
# - send() solo encola la trama (barato, se puede llamar desde la
#   interrupción). service() conecta, reconecta y envía; se llama desde el
#   lazo principal, así una red lenta no afecta el muestreo.
# - Protocolos: UDP (un datagrama por trama) o TCP (conexión persistente).

from time import ticks_ms, ticks_diff


class WifiLink:
    def __init__(self, cfg):
        self.cfg = cfg
        self.enabled = False
        self.queue = []
        self.dropped = 0
        self.sent = 0
        self.wlan = None
        self.sock = None
        self.addr = None
        self.last_try = None
        self.status_msg = "desactivado"
        self.pm_msg = "-"
        if not cfg.WIFI_ENABLE:
            return
        try:
            import network  # type: ignore
            import socket  # type: ignore
        except ImportError:
            self.status_msg = "sin radio (placa sin Wi-Fi: hace falta Pico W)"
            print("Wi-Fi:", self.status_msg)
            return
        self.network = network
        self.socket = socket
        try:
            import rp2  # type: ignore
            rp2.country(cfg.WIFI_COUNTRY)
        except Exception:
            pass
        try:
            self.wlan = network.WLAN(network.STA_IF)
            self.wlan.active(True)
            self._power_mode()
        except Exception as e:
            self.status_msg = "no se pudo activar la radio ({})".format(e)
            print("Wi-Fi:", self.status_msg)
            return
        self.enabled = True
        self.prefix = (cfg.WIFI_STATION_ID + " ") if cfg.WIFI_STATION_ID else ""
        self._connect()

    def _power_mode(self):
        """Aplica WIFI_POWER_MODE. Si el port no lo soporta, sigue igual."""
        mode = self.cfg.WIFI_POWER_MODE
        try:
            pm = getattr(self.wlan, "PM_" + mode)
            self.wlan.config(pm=pm)
            self.pm_msg = "ahorro " + mode
        except Exception as e:
            self.pm_msg = "ahorro por defecto ({} no disponible: {})".format(mode, e)
        print("Wi-Fi:", self.pm_msg)

    # ------------------------------------------------------------------
    def _connect(self):
        self.last_try = ticks_ms()
        try:
            if not self.wlan.isconnected():
                self.wlan.connect(self.cfg.WIFI_SSID, self.cfg.WIFI_PASSWORD)
            self.status_msg = "conectando a " + self.cfg.WIFI_SSID
        except Exception as e:
            self.status_msg = "error al conectar ({})".format(e)
        print("Wi-Fi:", self.status_msg)

    def _close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
        self.sock = None

    def _open(self):
        s = self.socket
        if self.addr is None:
            self.addr = s.getaddrinfo(self.cfg.WIFI_SERVER, self.cfg.WIFI_PORT)[0][-1]
        if self.cfg.WIFI_PROTOCOL == "TCP":
            sock = s.socket(s.AF_INET, s.SOCK_STREAM)
            sock.settimeout(2)
            sock.connect(self.addr)
        else:
            sock = s.socket(s.AF_INET, s.SOCK_DGRAM)
        self.sock = sock

    # ------------------------------------------------------------------
    def send(self, line):
        """Encola una trama (sin fin de línea)."""
        if not self.enabled:
            return
        self.queue.append(self.prefix + line + "\n")
        if len(self.queue) > self.cfg.WIFI_QUEUE_MAX:
            self.queue.pop(0)
            self.dropped += 1

    def service(self):
        if not self.enabled:
            return
        if not self.wlan.isconnected():
            self._close()
            if ticks_diff(ticks_ms(), self.last_try) > self.cfg.WIFI_RETRY_S * 1000:
                self._connect()
            return
        if self.status_msg.startswith("conectando"):
            self.status_msg = "conectado, IP " + self.wlan.ifconfig()[0]
            print("Wi-Fi:", self.status_msg)
        if not self.queue:
            return
        try:
            if self.sock is None:
                self._open()
            while self.queue:
                data = self.queue[0].encode()
                if self.cfg.WIFI_PROTOCOL == "TCP":
                    self.sock.send(data)
                else:
                    self.sock.sendto(data, self.addr)
                self.queue.pop(0)
                self.sent += 1
        except Exception as e:
            # Se reintenta en la próxima llamada (la trama queda en cola)
            self._close()
            self.status_msg = "conectado, error de envío ({})".format(e)

    def status(self):
        return "Wi-Fi: {} | {} | enviadas {} | en cola {} | descartadas {}".format(
            self.status_msg, self.pm_msg, self.sent, len(self.queue), self.dropped)
