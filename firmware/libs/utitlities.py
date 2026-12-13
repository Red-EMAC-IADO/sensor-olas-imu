from time import ticks_us, ticks_ms, ticks_diff
import math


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
