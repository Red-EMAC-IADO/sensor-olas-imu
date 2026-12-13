from time import ticks_us, ticks_ms, ticks_diff
import math
import libs.sdcard as sdcard
from machine import Pin, SPI  # type: ignore
import uos


def angle_short(u: float, v: float, w: float) -> float:
    # Eliminate all zero and one values.
    normal_force_norm = math.sqrt(u * u + v * v + w * w)
    angle_in_radians = math.acos(-v / normal_force_norm)
    degrees = 180 - (angle_in_radians * (180 / math.pi))
    return degrees


def inclination_angle(ay, az):
    # Calculate the angle in radians using the atan2 function
    angle = math.atan2(ay, az)
    if angle < 0:
        angle += 2 * math.pi
    return angle


def fuction_time_us(func):
    def wrapper(*args, **kwargs):
        t0 = ticks_us()
        result = func(*args, **kwargs)
        f_time = ticks_diff(ticks_us(), t0)
        print(f"{func.__name__} time: {f_time} us")
        return result
    return wrapper


def fuction_time_ms(func):
    def wrapper(*args, **kwargs):
        t0 = ticks_ms()
        result = func(*args, **kwargs)
        f_time = ticks_diff(ticks_ms(), t0)
        print(f"{func.__name__} time: {f_time} ms")
        return result
    return wrapper

# SD ----------------------------------------------------------------------
sd_spi = SPI(1,
             baudrate=1000000,
             polarity=0,
             phase=0,
             bits=8,
             firstbit=SPI.MSB,
             sck=Pin(10),
             mosi=Pin(11),
             miso=Pin(12))
sd = None


def check_mount_sd():
    global sd, sd_spi
    try:
        # Try accessing the "/sd" directory to check if the SD card is already mounted
        uos.listdir('/sd')
        print("SD card is mounted.")

        try:
            # Try accessing the "/sd/data" directory to check if it exists
            uos.listdir('/sd/data')
            print("Folder '/sd/data' already exists.")
            return True  # Both SD card is mounted and folder exists

        except OSError:
            # If an exception occurs, the folder doesn't exist, so we create it
            uos.mkdir('/sd/data')
            print("Folder '/sd/data' has been created.")
            return True  # SD card is mounted, but folder didn't exist and has been created

    except OSError:
        # If an exception occurs, the SD card is not mounted, so we mount it
        try:
            sd = sdcard.SDCard(sd_spi, Pin(13, Pin.OUT))
            uos.mount(sd, '/sd', readonly=False)
            print("SD card has been mounted.")
        except:
            # Error mounting SDcard
            print("Error mounting SDcard.")
            return False
        # Check if the '/sd/data' folder exists and create it if it doesn't
        try:
            uos.listdir('/sd/data')
            print("Folder '/sd/data' already exists.")
            return True  # SD card is now mounted and folder exists

        except OSError:
            uos.mkdir('/sd/data')
            print("Folder '/sd/data' has been created.")
            return True  # SD card is now mounted, but folder didn't exist and has been created


def save_data(data, path: str) -> bool:
    try:
        with open(path, 'a') as f:
            f.write(data  + "\n")
        return True
    except Exception as e:
        print("ERROR: saving data!", e)
        return False

def get_file_name(new_file: bool = True) -> str:
    """1.7: número siguiente al más alto existente (HT-data-NNN / WS-data-NNN).
    Antes se contaban los archivos: si se borraba uno, se podía volver a
    escribir sobre un archivo viejo."""
    n = -1
    try:
        for f in uos.listdir("/sd/data"):
            if (f.startswith("HT-data-") or f.startswith("WS-data-")) and f.endswith(".txt"):
                try:
                    n = max(n, int(f[8:-4]))
                except ValueError:
                    pass
    except Exception:
        pass
    return make_file_name(n + 1)

def remount_sd() -> bool:
    """1.7: desmonta y vuelve a montar la tarjeta (después de una falla)."""
    global sd
    try:
        uos.umount('/sd')
    except Exception:
        pass
    sd = None
    try:
        return check_mount_sd()
    except Exception:
        return False

def make_file_name(number: int) -> str:
    file_name = str(number)
    while len(file_name) < 3:
        file_name = "0" + file_name

    return f"sd/data/HT-data-{file_name}.txt"
