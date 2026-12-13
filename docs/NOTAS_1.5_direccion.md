# EMAC IMU – Firmware 1.5 (beta IA)

Basado en **1.4 (beta SD)**. Objetivo: que la **dirección de olas** deje de salir
casi aleatoria. Altura y período ola a ola (cruce por cero, factor 1,20) se
calculan **igual que en 1.4**.

> Estado: **beta, probado solo en simulación** (PC, con el firmware corriendo tal
> cual sobre lecturas de sensores sintéticas). Antes de usarlo en campo hay que
> hacer la verificación de ejes en banco (sección 5).

---

## 1. Por qué la dirección de 1.4 sale aleatoria

Encontré varias causas. Cada una por separado ya degrada mucho la medición:

1. **La boya sigue la pendiente de la ola.** Un cuerpo flotante que acompaña la
   superficie siente la "gravedad aparente" casi perpendicular a la superficie.
   Por eso las aceleraciones en el plano de la placa (x, z) son la diferencia
   entre la aceleración horizontal real y la proyección de la gravedad por la
   inclinación, dos términos de tamaño parecido que casi se cancelan. Lo que
   queda es sobre todo ruido, rolido propio y tirones del fondeo. Sin el
   giróscopo no hay forma de separar inclinación de aceleración horizontal (en
   1.4 el giróscopo no se leía).
2. **Ambigüedad de 180° en la regla de selección.** Se toma la velocidad
   horizontal de mayor módulo mientras la velocidad vertical es positiva. En una
   ola lineal, en esa media ola la velocidad horizontal pasa por valores
   positivos y negativos simétricos, así que el máximo cae con la misma
   probabilidad en la dirección de propagación o en la opuesta.
3. **Una sola muestra por ola** (el máximo) en vez de usar toda la ola: un pico
   de ruido decide la dirección.
4. **La boya gira y el rumbo se suma al final.** La dirección de cada ola se
   guarda relativa a la placa durante 10 minutos y recién al final se le suma
   el rumbo de ese instante. Si la boya rota sobre el fondeo (lo normal), se
   mezclan direcciones medidas con orientaciones distintas.
5. **Moda de 16 sectores sobre muy pocas olas.** `wd13` y `wd10` son la moda
   de unas 6 y 2 olas respectivamente. Con datos ruidosos, eso es casi un sorteo.
6. **Rumbo sin compensación de inclinación** (y solo con hard-iron). Con la boya
   inclinada y la inclinación magnética local (unos −38° en Bahía Blanca), el
   rumbo calculado con `atan2(mx, mz)` tiene errores de varios grados o más.
7. **El MPU6050 queda con el filtro interno en 260 Hz** (DLPF = 0) muestreado
   a 50 Hz: las vibraciones se "doblan" (aliasing) a la banda de olas.
8. **Errores de programa** que encontré de paso:
   - `signif_height(self.iw, ...)` usa `iw` (posición del buffer circular)
     como cantidad de olas: cuando el buffer dio la vuelta, las estadísticas
     usan solo las primeras `iw` olas.
   - Si `iw` queda en 0 o 1, `calc_mode([])` devuelve `None` y la línea
     `calc_mode(...) * 22.5` lanza `TypeError` dentro de la interrupción. En el
     simulador eso pasó en 2 de 14 escenarios, y ese período no emite `$WSTS`.

## 2. Qué hace 1.5

```
MPU6050 (acel+giro, ráfaga 14 bytes, DLPF 10 Hz)   QMC5883L (offset + escala)
            \                                          /
             +---- AHRS Mahony (libs/ahrs.py) --------+
                   actitud: giro integrado, corregido lento por gravedad
                   (inclinación) y compás (solo rumbo, compensado)
                              |
          aceleración en ejes de Tierra: Arriba, Norte, Este (+ pendientes)
                 /                                  \
  Por ola (accelerometer_gyro.py)             Por período (wave_direction.py)
  covarianza vel. vertical x acel. N/E        diezmado a 5 Hz, Welch 256 pts,
  durante toda la ola -> dirección            co/quad-espectros vertical-N/E,
  absoluta de cada ola; 1/3 y 1/10 por        Dp (pico), Dm (media), dispersión,
  suma vectorial (no moda)                    Hm0, Tp, control de calidad
```

- **Todo se pasa a ejes de Tierra en cada muestra.** La rotación de la boya deja
  de importar y no hay que sumar el rumbo al final.
- **Dirección espectral (método de boya direccional, heave/Norte/Este):**
  - a1 = −Q(z,N)/√(Szz·(SNN+SEE)), b1 = −Q(z,E)/√(…), dirección = atan2(b1, a1) + 180°
  - **Dp** usa la banda del pico (3 bins) y **Dm** toda la banda 0,05–0,8 Hz,
    ponderada por energía.
  - **r1** es la concentración direccional (0 a 1) y la **dispersión** sale de
    σ = √(2(1−r1)).
  - **K** = √((SNN+SEE)/Szz) es un control: en aguas profundas, con la boya
    siguiendo bien la ola, vale ≈ 1. Si se aleja mucho, sospechar del fondeo o
    de la orientación.
  - **Dp_slope**: la misma dirección calculada con las pendientes (método
    pitch-roll). Solo sirve si la boya sigue la pendiente. Se informa para
    comparar en campo cuál de los dos métodos es más estable en la microboya.
- **Dirección por ola:** covarianza entre la velocidad vertical y la aceleración
  horizontal N/E a lo largo de toda la ola. En una ola lineal las dos están en
  fase en la dirección de propagación, así que no hay ambigüedad de 180°.
- **Convención:** dirección **DE DONDE VIENEN** las olas, 0–360°, horaria desde
  el norte magnético. Sumando `MAGDEC` (imu.py) queda referida al norte
  geográfico.
- **Rumbo** (OUT0) y corrección del viento (OUT1): ahora salen del AHRS,
  compensados por inclinación.
- **Rendimiento:**
  - El MPU se lee en una sola transacción de 14 bytes con las escalas
    cacheadas (1.4 hacía 2 lecturas por muestra).
  - I2C a 400 kHz.
  - La FFT y la escritura de estadísticos (consola, UART y SD) se hacen en el
    lazo principal (`service()`), no dentro de la interrupción de 20 ms.
  - `main.py` lee la consola sin bloquear.

## 3. Salidas (qué cambia respecto de 1.4)

| Salida | 1.4 | 1.5 |
|---|---|---|
| `$HT` campo Dir | relativo al FRENTE (máx. de vel. horizontal) | **absoluto**, de donde viene (covarianza de la ola) |
| `$WSTS` campos 4 y 7 (wd13, wd10) | moda relativa | **absoluta**, suma vectorial del 1/3 y 1/10 más alto |
| `$WSTS` campo 10 (wdmode) | moda relativa | moda absoluta de las olas |
| `$WSTS` campo 12 | moda + rumbo | **Dp espectral** (absoluta) |
| OUT2 (dirección de ola) | wd13 + rumbo | **Dp** si Q = 0; si no, wd13 (configurable con `DIR_OUT_SOURCE`) |
| `$WDIR` (nueva) | – | ver abajo |
| SD | `HT-data-xxx.txt` | igual, más `WS-data-xxx.txt` con `$WSTS` y `$WDIR` |

`$WDIR\t t  Dp  Dm  spread  r1  K  Hm0  Tp  Dp_slope  r1_slope  Q  nseg  heading`

- `Q` (calidad): 0 = ok, 1 = poca energía (Hm0 < 0,05 m), 2 = baja concentración (r1 < 0,3), 3 = menos de 4 segmentos.
- `nseg`: segmentos de 51,2 s promediados (unos 21 en 590 s).
- Valor −1 = no calculable.

Comandos nuevos por consola: `DO` (orientación: `$ORI rumbo cabeceo rolido
inclinación aUp aN aE`, 1 por segundo) y `BT` (tiempo de cada muestreo en µs).

## 4. Parámetros

| Parámetro | Archivo | Valor | Descripción |
|---|---|---|---|
| `MAGDEC` | imu.py | 0 | Declinación magnética [°], + al Este |
| `ACC_MAP`, `MAG_MAP` | imu.py | ver archivo | Ejes de cada sensor → FRENTE/DERECHA/ABAJO. **Verificar (sección 5)** |
| `MPU_DLPF` | accelerometer_gyro.py | 5 (10 Hz) | Filtro interno del MPU6050 |
| `DIR_OUT_SOURCE` | accelerometer_gyro.py | 0 | 0 = Dp espectral, 1 = 1/3 por ola |
| `SPECTRAL_WARMUP_MS` | accelerometer_gyro.py | 60000 | Espera antes de empezar el espectro |
| `KP_RUN`, `KI_RUN`, `KM_RUN` | ahrs.py | 0,05 / 0,005 / 0,5 | Ganancias del AHRS |
| `FMIN`, `FMAX`, `NFFT` | wave_direction.py | 0,05 / 0,8 Hz / 256 | Banda y largo de segmento |

Durante los primeros 30 s (como en 1.4) se estima el bias del giróscopo, con
la boya quieta o flotando.

## 5. Verificación en banco (OBLIGATORIA antes de campo)

Los mapas de ejes se dedujeron del código de 1.4 (placa con Y hacia ARRIBA,
`-az` como frente del MPU y rumbo `atan2(mx, mz)` del QMC). No los pude ver
sobre la placa real. Con el comando `DO`:

1. **Quieto y nivelado:** inclinación ≈ 0°, cabeceo y rolido ≈ 0.
2. **Levantar el FRENTE** (nariz arriba): el cabeceo debe ponerse **positivo**.
3. **Bajar el lado DERECHO**: el rolido debe ponerse **positivo**.
4. **Girar en sentido horario (visto desde arriba)**: el rumbo debe **aumentar**
   y coincidir con una brújula cuando el FRENTE apunta al norte.
5. **Empujar el sensor rápido hacia el norte** (con el FRENTE hacia cualquier
   lado): `aN` debe dar un pulso **positivo** primero. Hacia el este, `aE`
   positivo.

Si algo da al revés, se corrige el signo o el índice en `ACC_MAP` o `MAG_MAP`,
sin tocar el resto. Después de cambiar la orientación del montaje hay que
recalibrar el compás (`CC`); 1.5 guarda además la escala por eje en
`compass_cal15.bin`.

## 6. Resultados en simulación

`tests/compare.py` genera oleaje direccional (JONSWAP, cos²ˢ) y una boya que
sigue el desplazamiento y la pendiente. Le agrega:
- rolido propio (0,9 Hz)
- inclinación media de 5°
- giro lento sobre el fondeo
- tirones del fondeo
- ruido y bias en los sensores
- campo magnético con inclinación −38°

Después corre **1.4 y 1.5 sin modificar**, con hardware simulado
(`tests/shim`). Son 14 escenarios y 28 períodos de 590 s:

| Método | Error RMS | Error medio abs. |
|---|---|---|
| 1.4 OUT2 (1/3 + rumbo) | 106° | 92° |
| 1.4 moda absoluta | 102° | 83° |
| **1.5 Dp espectral** | **5,5°** | **4,4°** |
| **1.5 Dm espectral** | **3,7°** | **2,8°** |
| **1.5 1/3 por ola** | **3,1°** | **2,5°** |
| 1.5 Dp por pendientes | 35° | 13° (falla si la boya no sigue la pendiente, como era de esperar) |

1.4 reproduce lo que se ve en campo (direcciones casi aleatorias). Además, en 2
escenarios tiró la excepción de `calc_mode`. El detalle está en
`tests/resultados_simulacion.txt`.

Para correrlo en la PC (requiere `numpy`):

```
python3 tests/compare.py "<carpeta 1.4 (beta SD)>" "<carpeta 1.5 (beta IA)>"
```

Los módulos nuevos compilan con `mpy-cross` y corren en MicroPython (puerto
unix v1.24) con resultados idénticos a CPython. El tiempo real en la Pico hay
que medirlo con `BT`: el muestreo debe quedar bien por debajo de 20 000 µs.
Cada ~25 s, la FFT corre en el lazo principal y tarda del orden de unos
cientos de ms en una Pico 1, intercalada con el muestreo.

## 7. Limitaciones y próximos pasos

- La simulación no modela interferencia magnética de la boya, el fondeo real
  ni la respuesta hidrodinámica de la microboya. **Falta validarlo en campo**,
  idealmente al lado de un sensor de referencia o con datos de viento.
- Altura y período siguen con el método de 1.4, que usa el módulo de la
  aceleración. Con el AHRS ya se dispone de la aceleración vertical verdadera
  (`up`) y de `Hm0`/`Tp` espectrales (en `$WDIR`), que podrían reemplazarlo
  en una versión siguiente.
- Calibración del compás: offset + escala por eje (hierro blando simplificado).
  Una calibración elipsoidal completa mejoraría el rumbo si hay mucho metal
  cerca.
- Las pruebas de `tests/` son solo para la PC: no hace falta copiarlas a la
  Pico.
