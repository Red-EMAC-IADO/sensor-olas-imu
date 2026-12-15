# Simulación de hardware para correr el firmware en PC (CPython).
import struct
STATE = {'acc': (0, 0, 16384), 'gyr': (0, 0, 0), 'mag': (0, 0, 0), 'adc': 0,
         'no_mpu': False, 'no_mag': False, 'reset': False}
PWRON_RESET = 1
WDT_RESET = 3
def reset_cause(): return PWRON_RESET
def reset(): STATE['reset'] = True

class Pin:
    OUT = 1
    IN = 0
    PULL_UP = 1
    def __init__(self, *a, **k): self.v = 0
    def value(self, v=None):
        if v is not None: self.v = v
        return self.v
    def on(self): self.v = 1
    def off(self): self.v = 0

class PWM:
    def __init__(self, pin, freq=0, duty_u16=0): self.d = duty_u16
    def duty_u16(self, d=None):
        if d is not None: self.d = d
        return self.d

class I2C:
    def __init__(self, bus, sda=None, scl=None, freq=0): self.bus = bus
    def _missing(self): return STATE['no_mpu'] if self.bus == 1 else STATE['no_mag']
    def scan(self):
        if self._missing(): return []
        return [0x68] if self.bus == 1 else [0x0D]
    def writeto_mem(self, addr, reg, data):
        if self._missing(): raise OSError(19)
    def _mpu(self, reg, n):
        ax, ay, az = STATE['acc']; gx, gy, gz = STATE['gyr']
        blk = struct.pack('>hhhhhhh', ax, ay, az, 0, gx, gy, gz)  # 0x3B..0x48
        if 0x3B <= reg < 0x3B + 14:
            return blk[reg - 0x3B: reg - 0x3B + n]
        if reg == 0x75: return bytes([0x68])
        return bytes([0] * n)
    def readfrom_mem(self, addr, reg, n):
        if self._missing(): raise OSError(19)
        if self.bus == 1:
            return self._mpu(reg, n)
        mx, my, mz = STATE['mag']
        return struct.pack('<hhh', mx, my, mz)[:n]
    def readfrom_mem_into(self, addr, reg, buf):
        d = self.readfrom_mem(addr, reg, len(buf))
        buf[:] = d

UART_LOG = []

class UART:
    def __init__(self, *a, **k): pass
    def write(self, s): UART_LOG.append(s)

class SPI:
    MSB = 0
    def __init__(self, *a, **k): pass

class Timer:
    PERIODIC = 1
    def __init__(self, *a, **k): pass
    def init(self, **k): pass
    def deinit(self): pass

class ADC:
    def __init__(self, *a): pass
    def read_u16(self): return STATE['adc']

class WDT:
    def __init__(self, **k): pass
    def feed(self): pass
