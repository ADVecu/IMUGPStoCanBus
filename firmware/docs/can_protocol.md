# Protocolo CAN de IMUGPStoCAN

Version del protocolo: **2** (va en el byte 0 de `STATUS`).

| Parametro | Valor por defecto | Donde se cambia |
|---|---|---|
| Velocidad | 500 kbit/s | `CAN_BITRATE` en `Core/Inc/can_bus.h` (125000, 250000, 500000 o 1000000) |
| IDs | estandar de 11 bits, base `0x100` | `CAN_BASE_ID` en `Core/Inc/telemetry.h` |
| Orden de bytes | little-endian (Intel) en todas las senales | |
| DLC | 8 en todas las tramas | |

Los tiempos de bit se calculan solos con el reloj APB1 real. A 72 MHz (APB1 36 MHz)
y 500 kbit/s queda prescaler 4, 18 tq, BS1 = 15, BS2 = 2, SJW = 1, punto de
muestreo 88.9 %. La primera linea de SWO despues del arranque los muestra.

Hay un archivo DBC con todo esto: [`imugps2can.dbc`](imugps2can.dbc). Sirve para
SavvyCAN, BusMaster, PCAN-View, Vector, `cantools` de Python, etc. El DBC usa
la base `0x100`; si se cambia `CAN_BASE_ID` hay que cambiar los IDs del DBC.

## Resumen

| ID | Nombre | Periodo | Contenido |
|---|---|---|---|
| `0x100` | IMU_ACCEL | 10 ms (100 Hz) | Aceleracion X, Y, Z, estado IMU, contador |
| `0x101` | IMU_GYRO | 10 ms (100 Hz) | Giro X, Y, Z, temperatura de la IMU |
| `0x102` | STATUS | 1 s | Version, flags, estado IMU, errores CAN, tiempo encendido |
| `0x110` | GPS_POSITION | en cada fix | Latitud, longitud |
| `0x111` | GPS_VELOCITY | en cada fix | Velocidad, rumbo, altitud |
| `0x112` | GPS_STATUS | en cada fix | Calidad del fix, satelites, HDOP, contador |
| `0x113` | GPS_TIME | en cada fix | Fecha y hora UTC |
| `0x10E` | CAL_RESULT | al calibrar | Resultado de la calibracion de montaje |
| `0x10F` | COMMAND (se recibe) | | Comandos al modulo: calibrar / borrar calibracion |
| `0x103` | ATTITUDE | 20 ms (50 Hz) | Inclinacion y pitch calculados, velocidad usada |
| `0x174` | MM5.10 YAW_Y | 10 ms | Para rusEFI: yaw rate, aceleracion lateral |
| `0x178` | MM5.10 ROLL_X | 10 ms | Para rusEFI: aceleracion longitudinal |
| `0x17C` | MM5.10 Z | 10 ms | Para rusEFI: aceleracion vertical |
| `0x1F0` | E46 ABS | 50 ms, solo con fix | Para rusEFI: velocidad GPS como velocidad de ruedas |
| `0x201` | (lo manda rusEFI) | | El modulo lee la velocidad del vehiculo del byte 6 |

`0x174`-`0x1F0` tienen ID fijo (no dependen de `CAN_BASE_ID`) porque son los que
espera rusEFI. Se desactivan con `TELEMETRY_RUSEFI_IMU` / `TELEMETRY_RUSEFI_VSS`
y las `0x100`/`0x101` con `TELEMETRY_RAW_IMU` (en `telemetry.h`).

Carga del bus a 500 kbit/s: ~550 tramas/s (IMU, MM5.10, ATTITUDE) + 4 por fix de
GPS (40/s a 10 Hz) + 20/s de E46, unos 80 kbit/s (~16 %).

Las tramas de GPS solo se envian si hay modulo GPS en el firmware y ha llegado
un dato nuevo. Si no hay modulo GPS, `STATUS.GpsPresent` = 0.

## Tramas

`int16`/`int32` son con signo (complemento a 2), `uint` sin signo. Valor fisico
= valor crudo x escala.

### 0x100 IMU_ACCEL (100 Hz)

| Bytes | Senal | Tipo | Escala | Unidad |
|---|---|---|---|---|
| 0-1 | AccX | int16 | 0.001 | g (1 mg/bit) |
| 2-3 | AccY | int16 | 0.001 | g |
| 4-5 | AccZ | int16 | 0.001 | g |
| 6 | ImuStatus | uint8 | | 0 = OK (ver tabla de estados) |
| 7 | ImuCounter | uint8 | | sube en 1 con cada muestra, el mismo valor que la IMU_GYRO que sigue |

Con la placa plana y quieta, AccZ = +1000 mg.

### 0x101 IMU_GYRO (100 Hz)

| Bytes | Senal | Tipo | Escala | Unidad |
|---|---|---|---|---|
| 0-1 | GyroX | int16 | 0.02 | grados/s (rango +-655 dps) |
| 2-3 | GyroY | int16 | 0.02 | grados/s |
| 4-5 | GyroZ | int16 | 0.02 | grados/s |
| 6-7 | ImuTemp | int16 | 0.1 | grados C (se actualiza cada 1 s) |

El giroscopio esta configurado a +-500 dps, asi que el rango de la trama alcanza.
Si se sube el rango del BMI088 a 1000 o 2000 dps, los valores se saturan en +-655 dps.

IMU_ACCEL e IMU_GYRO salen juntas, una detras de la otra, con la misma muestra.

### 0x102 STATUS (1 Hz)

| Bytes | Senal | Tipo | Descripcion |
|---|---|---|---|
| 0 | ProtocolVersion | uint8 | 1 |
| 1 | Flags | bits | bit 0 ImuOk, bit 1 GpsPresent, bit 2 GpsFix, bit 3 CanErrorPassive, bit 4 CanBusOff, bit 5 MountCalibrated |
| 2 | ImuStatus | uint8 | ver tabla de estados |
| 3 | CanTec | uint8 | contador de errores de transmision del bxCAN |
| 4-7 | Uptime | uint32 | segundos desde el arranque |

STATUS sigue saliendo aunque la IMU falle, asi se puede diagnosticar desde el bus.

Estados de la IMU (`ImuStatus`):

| Valor | Significado |
|---|---|
| 0 | OK |
| 1 | Error de SPI |
| 2 | El acelerometro no responde (ID distinto de 0x1E) |
| 3 | El giroscopio no responde (ID distinto de 0x0F) |
| 4 | El acelerometro no acepta la configuracion |
| 5 | El giroscopio no acepta la configuracion |

### 0x110 GPS_POSITION

| Bytes | Senal | Tipo | Escala | Unidad |
|---|---|---|---|---|
| 0-3 | Latitude | int32 | 1e-7 | grados, + = norte |
| 4-7 | Longitude | int32 | 1e-7 | grados, + = este |

### 0x111 GPS_VELOCITY

| Bytes | Senal | Tipo | Escala | Unidad |
|---|---|---|---|---|
| 0-1 | Speed | uint16 | 0.01 | m/s |
| 2-3 | Course | uint16 | 0.01 | grados (0 = norte) |
| 4-7 | Altitude | int32 | 0.001 | m sobre el nivel del mar |

### 0x112 GPS_STATUS

| Bytes | Senal | Tipo | Descripcion |
|---|---|---|---|
| 0 | FixQuality | uint8 | 0 sin fix, 1 GPS, 2 DGPS, 4 RTK fijo, 5 RTK flotante, 6 estimado (campo 6 de NMEA GGA) |
| 1 | FixType | uint8 | 0 desconocido, 1 sin fix, 2 = 2D, 3 = 3D (NMEA GSA) |
| 2 | Satellites | uint8 | satelites usados |
| 3 | Flags | bits | bit 0 TimeValid, bit 1 DateValid |
| 4-5 | Hdop | uint16 | x 0.01; 0xFFFF = desconocido |
| 6 | | | reservado (0) |
| 7 | GpsCounter | uint8 | sube en 1 con cada grupo de tramas GPS |

Sin fix, las tramas de GPS igual salen (si el GPS esta mandando NMEA) con
FixQuality = 0; en ese caso no usar la posicion.

### 0x113 GPS_TIME

| Byte | Senal | Tipo | Descripcion |
|---|---|---|---|
| 0 | Year | uint8 | anio - 2000 |
| 1 | Month | uint8 | 1-12 |
| 2 | Day | uint8 | 1-31 |
| 3 | Hour | uint8 | 0-23 (UTC) |
| 4 | Minute | uint8 | 0-59 |
| 5 | Second | uint8 | 0-60 |
| 6-7 | Millisecond | uint16 | 0-999 |

Validos solo si los bits TimeValid / DateValid de GPS_STATUS estan en 1.

### 0x103 ATTITUDE (50 Hz)

| Bytes | Senal | Tipo | Escala | Unidad |
|---|---|---|---|---|
| 0-1 | Roll | int16 | 0.01 | grados, + = inclinada a la derecha |
| 2-3 | Pitch | int16 | 0.01 | grados, + = nariz arriba (wheelie) |
| 4-5 | SpeedUsed | uint16 | 0.01 | km/h usada en el calculo |
| 6 | SpeedSource | uint8 | | 0 ninguna, 1 rusEFI (0x201), 2 GPS |
| 7 | AttitudeCounter | uint8 | | sube en 1 con cada trama |

Calculado en el modulo (ver `Core/Inc/attitude.h`): giroscopio integrado y
corregido hacia `atan(v * yaw_rate / g)` en marcha, o hacia la gravedad si la moto
va parada o sin velocidad. Sin velocidad (SpeedSource = 0) el valor en curvas
largas tiende a 0: no es confiable. Velocidad: la de rusEFI si llego en los
ultimos 500 ms, si no la del GPS con fix.

## Calibracion de montaje (0x10F / 0x10E)

Si la placa no va perfectamente plana, se calibra una vez con la moto **derecha
y quieta** (en paddock o con alguien sosteniendola), y queda guardado en flash
(sobrevive a apagar y a regrabar el firmware). Corrige hasta 30 grados de roll y
pitch de montaje; no corrige hacia donde apunta X en el plano (eso va con
`IMU_MOUNT_X/Y/Z`).

Se puede hacer con doble pulsacion del boton de reset (ver README) o enviando al
modulo la trama `0x10F` (ID estandar, 3 bytes):

| Bytes | Accion |
|---|---|
| `01 CA 1B` | Calibrar: mide 1 s y guarda |
| `02 CA 1B` | Borrar la calibracion |

Respuesta en `0x10E` CAL_RESULT:

| Byte | Senal | Descripcion |
|---|---|---|
| 0 | CalResult | 5 midiendo, 0 OK, 1 se movio (repetir), 2 mas de 30 grados, 3 error de flash, 4 borrada |
| 1 | CalValid | 1 si hay calibracion en uso |
| 2-3 | MountRoll | int16, 0.01 grados: inclinacion de montaje medida |
| 4-5 | MountPitch | int16, 0.01 grados |

Se aplica a MM5.10 y ATTITUDE (no a `0x100`/`0x101`, que van crudas del sensor).
`STATUS` bit 5 indica si hay calibracion. Desde rusEFI se puede mandar con Lua:
`txCan(1, 0x10F, 0, {0x01, 0xCA, 0x1B})`.

## Compatibilidad con rusEFI

### IMU: tramas Bosch MM5.10 (`imuType` = MM5.10)

Las lee `can_rx.cpp` de rusEFI. Cada valor es uint16 little-endian con offset
0x8000 (0x8000 = 0). Ejes del vehiculo (X adelante, Y izquierda, Z arriba),
segun `IMU_MOUNT_X/Y/Z` en `telemetry.h`.

| ID | Bytes 0-1 | Bytes 4-5 |
|---|---|---|
| `0x174` | yaw rate (giro Z), 0.005 grados/s por bit (+-163 grados/s) | aceleracion Y (lateral), 0.0001274 g por bit (+-4.17 g) |
| `0x178` | roll rate (giro X; rusEFI no lo lee) | aceleracion X (longitudinal) |
| `0x17C` | pitch rate (giro Y; rusEFI no lo lee) | aceleracion Z (vertical) |

Bytes 2-3 = 0x8000 y 6-7 = 0 (rusEFI no los usa). Estas tres tramas van con un
filtro pasa-bajos Butterworth de 2do orden de 10 Hz (como el MM5.10 real, que
filtra a ~15 Hz) para quitar la vibracion del motor; se cambia o desactiva (0) con
`MM510_LPF_ACC_HZ` / `MM510_LPF_GYRO_HZ` en `telemetry.h`. ATTITUDE y
`0x100`/`0x101` van sin filtrar. En rusEFI quedan en
`accelerationLat`, `accelerationLon`, `accelerationVert` y `gyroYaw`: gauges,
datalog y Lua (`getOutput("accelerationLat")`). rusEFI no los usa para ningun
control. Se ignoran si `useSpiImu` esta activado. La opcion "VAG" de rusEFI no
hace nada (el codigo esta comentado).

### Velocidad: BMW E46 ABS `0x1F0` (CAN VSS = BMW e46)

Las 4 "ruedas" llevan la velocidad del GPS: uint16 little-endian, km/h x 16.
rusEFI promedia las traseras (bytes 4-7) y la redondea a km/h enteros
(`processBMW_e46`); si pasan 500 ms sin trama la marca invalida. Solo se manda
con fix. En rusEFI: *Enable CAN VSS*, tipo *BMW e46* (y *CAN VSS scaling* = 1).

### Velocidad de rusEFI: `0x201`

Con *Enable verbose CAN TX* (base 0x200 por defecto), rusEFI manda la trama
"Speeds" en base + 1: bytes 0-1 RPM, byte 6 velocidad del vehiculo en km/h. El
modulo la usa para el calculo de inclinacion si llego en los ultimos 500 ms. Si
la velocidad de rusEFI viene de nuestro propio E46, el modulo recibe de vuelta la
misma velocidad GPS: no pasa nada.

### IDs que rusEFI tambien usa

Con la configuracion por defecto no hay choques. Solo chocarian estas opciones de
rusEFI (ninguna aplica a una moto): tablero *VAG MQB* (manda `0x107`), tablero o
*CAN VSS* *Honda* (`0x17C`), tablero *Mazda* (manda `0x201` con otro formato).
Wideband AEM/rusEFI usan `0x180`-`0x19F`, TunerStudio por CAN `0x710`/`0x720`.

## Ejemplo de decodificacion

Trama `0x101`: `32 00 CE FF 00 80 0C 01`

- GyroX = 0x0032 = 50 -> 1.00 dps
- GyroY = 0xFFCE = -50 -> -1.00 dps
- GyroZ = 0x8000 = -32768 -> saturado (-655.36 dps)
- ImuTemp = 0x010C = 268 -> 26.8 C

## Comportamiento sin nadie en el bus

El bxCAN reintenta cada trama hasta que otro nodo le hace ACK. Si el modulo esta
solo en el bus (o los cables CAN_H/CAN_L estan sueltos), los 3 mailboxes se
llenan y las tramas nuevas se descartan (`can_bus_stats.tx_dropped` en Live Watch),
el resto del firmware sigue normal. Cuando aparece otro nodo, las tramas vuelven a
salir solas. Si hay bus-off, el bxCAN se recupera automaticamente.

Para probar con un solo analizador (USB-CAN, PCAN, CANable, etc.) basta con que
este en modo normal, no en "listen only", porque tiene que hacer ACK.

## Hardware

- Transceptor U5 = TJA1051T/3. Su pin S (standby/silent) esta a GND en la placa:
  siempre en modo normal, el MCU no lo controla. VCC a +5V, VIO a +3.3VA.
- Terminacion: R9 = 120 ohm fija entre CAN_H y CAN_L. Si el modulo no esta en
  un extremo del bus, hay que quitar R9.
- bxCAN: PA11 = CAN_RX, PA12 = CAN_TX (AF9).
