#test_Compass
# Diagnóstico HMC/QMC para Raspberry Pi Pico (MicroPython)
# Prueba automática para módulos HMC5883L / clones (HA5883..., etc.)
from machine import Pin, I2C
import time, math

# Ajustá pines/freq si hace falta
i2c = I2C(0, scl=Pin(17), sda=Pin(16), freq=100000)

candidates = [0x0D, 0x1E]

def scan():
    s = i2c.scan()
    print("I2C scan:", [hex(x) for x in s])
    return s

def read_regs(addr, start=0x00, n=13):
    try:
        data = i2c.readfrom_mem(addr, start, n)
        return list(data)
    except Exception as e:
        # lectura fallida
        return None

def dump_regs(addr):
    print("\n--- Dump regs 0x00..0x0C en 0x{:02X} ---".format(addr))
    regs = read_regs(addr, 0x00, 13)
    if regs is None:
        print("  Error de lectura (excepción).")
        return
    for i, v in enumerate(regs):
        print("  0x{:02X}: 0x{:02X}".format(i, v))

def read_id_hmc(addr):
    try:
        idb = i2c.readfrom_mem(addr, 0x0A, 3)  # ID A,B,C
        return idb
    except Exception:
        return None

def init_hmc(addr):
    try:
        i2c.writeto_mem(addr, 0x00, bytes([0x70]))  # CRA: 8 average, 15Hz, normal
        i2c.writeto_mem(addr, 0x01, bytes([0x20]))  # CRB: gain 1.3
        i2c.writeto_mem(addr, 0x02, bytes([0x00]))  # Mode: continuous
        time.sleep_ms(10)
        return True
    except Exception:
        return False

def read_hmc_raw(addr):
    try:
        data = i2c.readfrom_mem(addr, 0x03, 6)
        # HMC uses big-endian order: X MSB, X LSB, Z MSB, Z LSB, Y MSB, Y LSB
        x = int.from_bytes(data[0:2], 'big', signed=True)
        z = int.from_bytes(data[2:4], 'big', signed=True)
        y = int.from_bytes(data[4:6], 'big', signed=True)
        return x, y, z
    except Exception:
        return None

def raw_command_read(addr):
    try:
        i2c.writeto(addr, b'\x00')  # apuntar registro 0
        raw = i2c.readfrom(addr, 6)
        return raw
    except Exception as e:
        return None

# --- Ejecución ---
found = scan()

for addr in candidates:
    print("\n--- Probando dirección 0x{:02X} ---".format(addr))
    if addr not in found:
        print("  La dirección 0x{:02X} no aparece en el scan.".format(addr))
    else:
        dump_regs(addr)
        idb = read_id_hmc(addr)
        print("  ID regs (0x0A-0x0C):", idb)

        print("  Intentando inicializar como HMC5883L...")
        ok = init_hmc(addr)
        print("    init_hmc ->", ok)
        time.sleep_ms(20)
        vals = read_hmc_raw(addr)
        print("    read_hmc_raw ->", vals)

        print("  Lectura por comando directo (writeto/readfrom):")
        raw = raw_command_read(addr)
        print("    raw ->", raw)

print("\n--- Diagnóstico completo ---")
print("Interpretación rápida:")
print(" - Si 'ID regs' devuelve b'H43', b'HMC' o similar -> es HMC.")
print(" - Si dump_regs muestra bytes no todos 0 en 0x00..0x05 y read_hmc_raw devuelve tupla con valores != 0 -> sensor FUNCIONA.")
print(" - Si TODO sigue siendo 0 (excepto quizá 0x0C=0x01) -> módulo defectuoso / firmware clon no funcional / alimentación incorrecta.")
