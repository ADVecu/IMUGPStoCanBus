# Protocolo CAN de IMUGPStoCAN

Version del protocolo: **1** (va en el byte 0 de `STATUS`).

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

Carga del bus a 500 kbit/s: unas 200 tramas/s de IMU + 4 tramas por fix de GPS
(40/s a 10 Hz), menos del 15 %.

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
| 1 | Flags | bits | bit 0 ImuOk, bit 1 GpsPresent, bit 2 GpsFix, bit 3 CanErrorPassive, bit 4 CanBusOff |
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
