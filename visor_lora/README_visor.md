# Visor de olas por LoRa (Meshtastic) — EMAC IMU 1.75

Programa para la PC que recibe los mensajes de las boyas por la red LoRa
Meshtastic, se queda **solo con los de las boyas** (los que empiezan con
`EMAC`), los guarda en archivos mensuales y los muestra en un **mapa web**
con la posición GPS de cada boya, sus últimos valores y su historial.

```
Boya: Pico ──UART──> Heltec (Meshtastic)  ))) LoRa )))  Heltec receptor ──USB──> PC: visor_lora.py ──> navegador / celular
```

Cada boya manda una línea por período (modo `UART_MODE = 'MESH'` del firmware 1.75):

```
EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245
```

y su Heltec publica además la posición GPS (manual 1.75, sección 16.4.1).
El visor asocia cada boya con el nodo Meshtastic que la manda, así que la
posición que llega de ese nodo se dibuja en el mapa como la de la boya.
Los demás mensajes del canal (chats de las lanchas, etc.) no se guardan.

## 1. Probarlo sin receptor (simulación)

Solo necesita Python 3.8 o más nuevo, sin instalar nada:

```bash
cd "Code/1.75 (LoRa)/visor_lora"
python3 visor_lora.py --simular
```

Abrí <http://localhost:8080>. Aparecen 3 boyas inventadas frente a Monte
Hermoso, Pehuen Có y el canal de Bahía Blanca, con 12 h de historial y un
mensaje nuevo cada 5 s. EMAC03 está "callada" los primeros minutos para ver
cómo se muestra una boya sin datos recientes (en gris). Los datos de la
simulación se guardan en `equipos_simulacion/`, separados de los reales.
Se corta con Ctrl+C.

## 2. Con el receptor real

1. Configurá el Heltec receptor una vez, igual que el de la boya: región
   **ANZ**, mismo canal primario (nombre y clave). No necesita el módulo
   serial ni el GPS.
2. Conectalo por USB a la PC.
3. Instalá la librería y arrancá:

```bash
pip install meshtastic            # o, sin instalar nada:
python3 visor_lora.py             #   uv run --with meshtastic visor_lora.py
```

Busca el nodo solo. Si hay más de un equipo serie conectado:
`python3 visor_lora.py --puerto /dev/ttyACM0` (en Windows `--puerto COM5`).
Un nodo Meshtastic con Wi-Fi también sirve: `--tcp 192.168.1.50`.

Si se desconecta el USB, el programa sigue funcionando y reintenta solo
(cada 5 s, después hasta cada 60 s). El estado se ve arriba en la página.

En Linux el usuario tiene que estar en el grupo `dialout` para abrir el
puerto (una vez: `sudo usermod -aG dialout $USER` y volver a iniciar sesión).

## 3. La página

- **Lista** a la izquierda: cada boya con H1/3, Hmax, T1/3, Tp, Dir, hace
  cuánto llegó el último mensaje, posición, nodo y número de mensaje. Si no
  llega nada en `STALE_MIN` minutos (30) aparece "sin datos recientes" y el
  marcador se pone gris.
- **Mapa**: un marcador por boya con su altura y período; la flecha apunta
  hacia **dónde van** las olas (Dir es de dónde **vienen**, como en todo el
  firmware). La línea fina es el recorrido del GPS (borneo del fondeo). Al
  tocar el marcador se ven todos los valores y la calidad de la señal (SNR, RSSI).
- **Historial** de la boya elegida (7 días): gráficos de altura, período y
  dirección, o la tabla; el botón **CSV** baja todos los datos.
- **Desde el celular**: si el celular está en la misma red Wi-Fi que la PC,
  abrí `http://<IP de la PC>:8080` (el programa muestra la dirección al
  arrancar). La página se acomoda a la pantalla del teléfono.
- **Sin Internet** (por ejemplo a bordo): Leaflet viene incluido y cada parte
  del mapa que se miró una vez con Internet queda guardada en
  `~/.cache/visor_lora/mosaicos/` (fuera de Dropbox, `TILE_CACHE`).
  Antes de salir, recorré la zona con Internet en los zooms que vayas a usar.

## 4. Archivos

Misma estructura que el servidor Wi-Fi (`server/`), con otro prefijo para
no mezclar los orígenes:

```
equipos/EMAC01/datos/LORA_2026-12.txt
```

Una línea por mensaje, con la hora de recepción (UTC) y separadores TAB:

```
2026-12-16T00:30:05Z	$MESH	EMAC01 #12 H1/3 1.32m Hmax 2.41m T1/3 7.2s Tp 9.8s Dir 245	!a1b2c3d4	6.5	-95
2026-12-16T00:30:41Z	$POS	!a1b2c3d4	-39.045120	-61.280330	3
```

- `$MESH`: el mensaje tal como llegó, el nodo que lo mandó, SNR [dB] y RSSI [dBm].
- `$POS`: nodo, latitud, longitud y altura [m] (solo cuando la posición cambia).

Al arrancar, el visor relee este mes y el anterior, así el mapa y los
gráficos no empiezan vacíos. El registro del programa queda en
`equipos/visor_lora.log`.

## 5. Configuración

Todo está en `visor_config.py` (comentado): puerto, prefijos aceptados
(`PREFIXES`, por defecto `["EMAC"]`), carpetas, prefijo de archivo, puerto de
la página (8080), días de historial, minutos para "sin datos recientes",
centro del mapa y servidor de mosaicos. Las opciones `--puerto`, `--tcp`,
`--http` y `--datos` tienen prioridad sobre el archivo.

## 6. Prueba automática

```bash
python3 tests/test_visor_lora.py visor_lora
```

Comprueba la lectura de la línea (también con `Tp --` y `Dir --`), el filtro,
la posición que llega antes o después del primer mensaje, el archivo mensual,
la recarga del historial, el CSV, la página y la simulación.

Leaflet 1.9.4 (licencia BSD-2, `static/leaflet/LICENSE`). Mapas © colaboradores
de OpenStreetMap.
