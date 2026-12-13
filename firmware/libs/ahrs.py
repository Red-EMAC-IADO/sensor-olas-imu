# EMAC IMU 1.6 (beta IA)  -  ganancias en config.py (sección 8)
# Filtro de actitud (AHRS) tipo Mahony con giróscopo + acelerómetro + magnetómetro.
#
# Para qué sirve:
#   En una boya que sigue la pendiente de la ola, el acelerómetro solo "ve" casi
#   siempre la normal a la superficie: la aceleración horizontal real queda
#   enmascarada por la proyección de la gravedad (inclinación). El único modo de
#   separar inclinación de aceleración horizontal es conocer la actitud con el
#   giróscopo. Este filtro integra el giróscopo y corrige lentamente con la
#   gravedad (inclinación) y el compás (rumbo), y permite llevar la aceleración
#   medida a ejes fijos a la Tierra: Norte, Este y Abajo (NED).
#
# Convenciones:
#   Cuerpo (boya):  F = FRENTE, R = DERECHA, D = ABAJO  (terna derecha)
#   Tierra:         N = Norte magnético, E = Este, D = Abajo
#   q = (w, x, y, z) rota vectores del cuerpo a la Tierra.
#
# Compatible con MicroPython y CPython (para las pruebas en PC).

import math


class Mahony:
    # Ganancias en operación (boya en el agua). Kp bajo = la gravedad solo
    # corrige la deriva lenta (constante de tiempo ~1/Kp s), así las
    # aceleraciones de la ola no "inclinan" la estimación.
    KP_RUN = 0.05
    KI_RUN = 0.005
    KM_RUN = 0.5      # ganancia del compás (solo corrige rumbo)
    # Ganancias de arranque (convergencia rápida)
    KP_FAST = 2.0
    KI_FAST = 0.0
    KM_FAST = 2.0
    # Si |a| se aparta de 1 g más que esto, no se usa la gravedad en ese paso
    ACC_GATE = 0.15

    def __init__(self, cfg=None):
        # 1.6: ganancias de operación desde config.py (sección 8)
        if cfg is not None:
            self.KP_RUN = cfg.AHRS_KP
            self.KI_RUN = cfg.AHRS_KI
            self.KM_RUN = cfg.AHRS_KM
        self.q0, self.q1, self.q2, self.q3 = 1.0, 0.0, 0.0, 0.0
        self.ibx, self.iby, self.ibz = 0.0, 0.0, 0.0   # integral (bias de giro) rad/s
        self.kp, self.ki, self.km = self.KP_FAST, self.KI_FAST, self.KM_FAST
        self.initialized = False
        # Matriz de rotación cacheada (cuerpo -> Tierra)
        self.R = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]

    def set_fast(self, fast):
        if fast:
            self.kp, self.ki, self.km = self.KP_FAST, self.KI_FAST, self.KM_FAST
        else:
            self.kp, self.ki, self.km = self.KP_RUN, self.KI_RUN, self.KM_RUN

    # ------------------------------------------------------------------
    def init_from(self, ax, ay, az, mx, my, mz):
        """Actitud inicial a partir de gravedad y campo magnético (TRIAD).
        a = fuerza específica en cuerpo (apunta hacia ARRIBA en reposo)."""
        na = math.sqrt(ax * ax + ay * ay + az * az)
        if na < 1e-6:
            return False
        dx, dy, dz = -ax / na, -ay / na, -az / na          # Abajo en cuerpo
        # Este = Abajo x m
        ex = dy * mz - dz * my
        ey = dz * mx - dx * mz
        ez = dx * my - dy * mx
        ne = math.sqrt(ex * ex + ey * ey + ez * ez)
        if ne < 1e-9:
            return False
        ex, ey, ez = ex / ne, ey / ne, ez / ne
        # Norte = Este x Abajo
        nx = ey * dz - ez * dy
        ny = ez * dx - ex * dz
        nz = ex * dy - ey * dx
        # R = filas (N, E, D) expresadas en cuerpo
        self._from_matrix(nx, ny, nz, ex, ey, ez, dx, dy, dz)
        self.initialized = True
        return True

    def _from_matrix(self, r00, r01, r02, r10, r11, r12, r20, r21, r22):
        tr = r00 + r11 + r22
        if tr > 0:
            s = math.sqrt(tr + 1.0) * 2
            w = 0.25 * s
            x = (r21 - r12) / s
            y = (r02 - r20) / s
            z = (r10 - r01) / s
        elif r00 > r11 and r00 > r22:
            s = math.sqrt(1.0 + r00 - r11 - r22) * 2
            w = (r21 - r12) / s
            x = 0.25 * s
            y = (r01 + r10) / s
            z = (r02 + r20) / s
        elif r11 > r22:
            s = math.sqrt(1.0 + r11 - r00 - r22) * 2
            w = (r02 - r20) / s
            x = (r01 + r10) / s
            y = 0.25 * s
            z = (r12 + r21) / s
        else:
            s = math.sqrt(1.0 + r22 - r00 - r11) * 2
            w = (r10 - r01) / s
            x = (r02 + r20) / s
            y = (r12 + r21) / s
            z = 0.25 * s
        n = math.sqrt(w * w + x * x + y * y + z * z)
        self.q0, self.q1, self.q2, self.q3 = w / n, x / n, y / n, z / n
        self._update_matrix()

    def _update_matrix(self):
        w, x, y, z = self.q0, self.q1, self.q2, self.q3
        R = self.R
        R[0][0] = 1 - 2 * (y * y + z * z)
        R[0][1] = 2 * (x * y - w * z)
        R[0][2] = 2 * (x * z + w * y)
        R[1][0] = 2 * (x * y + w * z)
        R[1][1] = 1 - 2 * (x * x + z * z)
        R[1][2] = 2 * (y * z - w * x)
        R[2][0] = 2 * (x * z - w * y)
        R[2][1] = 2 * (y * z + w * x)
        R[2][2] = 1 - 2 * (x * x + y * y)

    # ------------------------------------------------------------------
    def update(self, gx, gy, gz, ax, ay, az, mx, my, mz, dt):
        """gx..gz en rad/s (cuerpo, bias ya restado), a en g, m en cualquier
        unidad (calibrado), dt en segundos."""
        if not self.initialized:
            self.init_from(ax, ay, az, mx, my, mz)
            return
        R = self.R
        ex = ey = ez = 0.0

        # --- Corrección por gravedad (inclinación) ---
        na = math.sqrt(ax * ax + ay * ay + az * az)
        # Arriba estimado, en cuerpo: v = R^T (0,0,-1) = -(fila 3 de R)
        vx, vy, vz = -R[2][0], -R[2][1], -R[2][2]
        if na > 1e-6 and abs(na - 1.0) < self.ACC_GATE:
            ax, ay, az = ax / na, ay / na, az / na
            ex = ay * vz - az * vy
            ey = az * vx - ax * vz
            ez = ax * vy - ay * vx
            ex *= self.kp
            ey *= self.kp
            ez *= self.kp

        # --- Corrección por compás, proyectada sobre la vertical (solo rumbo) ---
        nm = math.sqrt(mx * mx + my * my + mz * mz)
        if nm > 1e-9 and self.km > 0:
            mx, my, mz = mx / nm, my / nm, mz / nm
            # campo en Tierra
            hN = R[0][0] * mx + R[0][1] * my + R[0][2] * mz
            hE = R[1][0] * mx + R[1][1] * my + R[1][2] * mz
            hD = R[2][0] * mx + R[2][1] * my + R[2][2] * mz
            bN = math.sqrt(hN * hN + hE * hE)
            # dirección de referencia en cuerpo: w = R^T (bN, 0, hD)
            wx = R[0][0] * bN + R[2][0] * hD
            wy = R[0][1] * bN + R[2][1] * hD
            wz = R[0][2] * bN + R[2][2] * hD
            cx = my * wz - mz * wy
            cy = mz * wx - mx * wz
            cz = mx * wy - my * wx
            # solo la componente sobre la vertical (v = arriba en cuerpo)
            p = (cx * vx + cy * vy + cz * vz) * self.km
            ex += p * vx
            ey += p * vy
            ez += p * vz

        # --- Integral (estima bias residual del giróscopo) ---
        if self.ki > 0:
            self.ibx += self.ki * ex * dt
            self.iby += self.ki * ey * dt
            self.ibz += self.ki * ez * dt
            gx += self.ibx
            gy += self.iby
            gz += self.ibz
        gx += ex
        gy += ey
        gz += ez

        # --- Integración del cuaternión ---
        h = 0.5 * dt
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        self.q0 = q0 + h * (-q1 * gx - q2 * gy - q3 * gz)
        self.q1 = q1 + h * (q0 * gx + q2 * gz - q3 * gy)
        self.q2 = q2 + h * (q0 * gy - q1 * gz + q3 * gx)
        self.q3 = q3 + h * (q0 * gz + q1 * gy - q2 * gx)
        n = math.sqrt(self.q0 * self.q0 + self.q1 * self.q1 +
                      self.q2 * self.q2 + self.q3 * self.q3)
        self.q0 /= n
        self.q1 /= n
        self.q2 /= n
        self.q3 /= n
        self._update_matrix()

    # ------------------------------------------------------------------
    def to_earth(self, x, y, z):
        R = self.R
        return (R[0][0] * x + R[0][1] * y + R[0][2] * z,
                R[1][0] * x + R[1][1] * y + R[1][2] * z,
                R[2][0] * x + R[2][1] * y + R[2][2] * z)

    def slopes(self):
        """Pendiente de la superficie (si la boya la sigue): dEta/dN, dEta/dE.
        El eje ARRIBA de la boya en Tierra es u = -(col. 3 de R)."""
        R = self.R
        uN, uE, uD = -R[0][2], -R[1][2], -R[2][2]
        uz = -uD
        if uz < 0.2:
            return 0.0, 0.0
        return -uN / uz, -uE / uz

    def euler_deg(self):
        """Rumbo (0-360, del FRENTE), cabeceo y rolido en grados."""
        R = self.R
        yaw = math.degrees(math.atan2(R[1][0], R[0][0])) % 360
        s = -R[2][0]
        s = 1.0 if s > 1.0 else (-1.0 if s < -1.0 else s)
        pitch = math.degrees(math.asin(s))
        roll = math.degrees(math.atan2(R[2][1], R[2][2]))
        return yaw, pitch, roll

    def tilt_deg(self):
        uz = self.R[2][2]
        uz = 1.0 if uz > 1.0 else (-1.0 if uz < -1.0 else uz)
        return math.degrees(math.acos(uz))
