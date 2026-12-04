# Firmware IMUGPStoCAN

Firmware para el modulo que lee la IMU de la placa (BMI088) y un GPS por serie,
y envia los datos por CAN.

**Estado actual:** paso 5, IMU y GPS por CAN a 500 kbit/s, compatibles con rusEFI
(IMU MM5.10 y velocidad E46), con angulo de inclinacion calculado (con salida por SWO).

## Hardware (segun el proyecto KiCad)

| Bloque | Componente | Interfaz en el MCU |
|---|---|---|
| MCU | U2 STM32F303K8T6 (Cortex-M4F, 64 KB flash, 12 KB RAM, LQFP32) | |
| Reloj | Y1 cristal 8 MHz | PF0 / PF1 (HSE), SYSCLK 72 MHz |
| IMU | U6 Bosch BMI088 | SPI1: SCK PA5, MISO PA6, MOSI PA7, CS acel PA4, CS giro PB0, INT acel PB1, INT giro PA0 |
| GPS | Ebyte E108-GN03G-485 por J1 (RS-485 con U4 SN65HVD1781, o TTL directo, segun JP2/JP3) | USART2: TX PA2, RX PA3, DIR RS-485 PA1 |
| CAN | U5 TJA1051T/3, terminacion R9 120 ohm | bxCAN: RX PA11, TX PA12 |
| Depuracion | J2 Tag-Connect TC2030-NL | SWDIO PA13, SWCLK PA14, SWO PB3, NRST |

### LEDs

Todos son **activos en bajo** (anodo a +3.3 V por RN1 de 470 ohm, catodo al MCU).

| LED | Color | Red | Pin MCU |
|---|---|---|---|
| D4 | Rojo | LED1 | PA8 (pin 18) |
| D5 | Verde | LED2 | PA9 (pin 19) |
| D6 | Azul | LED3 | PA10 (pin 20) |
| D7 | Amarillo | LED4 | PB4 (pin 27) |
| D3 | Azul | 12V_PROT | no lo controla el MCU (LED de alimentacion) |

El mapa completo de pines esta en [`Core/Inc/board.h`](Core/Inc/board.h).

## Prueba de LEDs (paso 1)

El paso 1 era solo esta secuencia; ahora queda un barrido corto al arrancar.

Al encender, se repite esta secuencia:

1. Cada LED se enciende solo durante 500 ms: rojo, verde, azul, amarillo.
2. Los cuatro encendidos 1 s.
3. Todos apagados 500 ms.

D3 debe estar encendido siempre que haya 12 V.
Si los cuatro parpadean juntos muy rapido, el firmware cayo en `Error_Handler`.

## Prueba de la IMU (BMI088)

Al encender hay un barrido corto de los 4 LEDs (rojo, verde, azul, amarillo) y
despues se inicializa el BMI088 (U6). Se lee a 100 Hz.

| LEDs | Significado |
|---|---|
| Verde parpadea (1 Hz) | IMU OK, leyendo datos |
| Azul encendido | Placa inclinada mas de ~30 grados (\|ax\| o \|ay\| > 0.5 g) |
| Amarillo encendido (con verde parpadeando) | Girando a mas de 30 grados/s |
| Rojo fijo | El acelerometro no responde (ID distinto de 0x1E) |
| Rojo + amarillo fijos | El giroscopio no responde (ID distinto de 0x0F) |
| Rojo parpadea rapido | El ID responde pero no acepta la configuracion, o errores de SPI |

Si falla, reintenta cada segundo. Prueba rapida sin depurador: con la placa
plana solo parpadea el verde; al inclinarla se enciende el azul, y al girarla
rapido el amarillo.

Configuracion (en `Core/Inc/bmi088.h`): acelerometro +-6 g y giroscopio
+-500 dps, ambos a 100 Hz. SPI1 en modo 3 a 4.5 MHz.

### Ver los datos por SWO

Cada 100 ms sale una linea por SWO (PB3, ya esta en el Tag-Connect):

```
ax_mg ay_mg az_mg  gx_cdps gy_cdps gz_cdps  temp_dC
    12    -35   1003       14     -22       5   268
```

Aceleracion en mili-g, giro en centesimas de grado/s y temperatura en decimas
de grado C. Con la placa quieta y plana, `az_mg` debe dar cerca de 1000.
Al arrancar tambien sale una linea con los ID leidos de los dos chips.

- **STM32CubeProgrammer:** conectar por SWD, ir a *SWV* (icono de la izquierda),
  poner *System clock* = 72 MHz, *Core clock* 72 MHz, estimulo puerto 0, y *Start*.
- **VS Code (Cortex-Debug):** la configuracion *Depurar (ST-Link + OpenOCD)*
  ya tiene SWO activado; el texto sale en la pestana *Output > SWO: SWO*.
- **Live Watch:** en el depurador, agregar la variable global `imu` (tiene los
  valores en float: `acc_g`, `gyr_dps`, `temp_c`), y tambien `imu_status`,
  `imu_acc_id`, `imu_gyr_id`, `imu_samples` e `imu_spi_errors`.

Si el cristal de 8 MHz no arranca, el reloj cae a 64 MHz y el SWO se veria
como basura con 72 MHz configurado: la primera linea de SWO dice el SYSCLK real.

## GPS (Ebyte E108-GN03G-485)

El GPS se recibe por USART2. El modulo viene de fabrica a 9600 8N1 y 1 Hz; el
firmware lo pasa a **115200 y 10 Hz** al arrancar (ver *rusEFI e inclinacion*).
El DMA copia los bytes a un buffer circular de 2 KB y `gps_poll()`, llamado
desde el bucle principal, los pasa por el parser NMEA. No usa interrupciones ni
bloquea (salvo ~150 ms al configurar el GPS al arrancar).

### Conexion

Cable del modulo -> J1:

| Cable E108-GN03G-485 | Senal | J1 |
|---|---|---|
| Rojo | VCC (2.7 a 5.5 V) | alimentacion |
| Verde | TXD/A (RS-485 A) | pin 8 `GPS_A` |
| Blanco | RXD/B (RS-485 B) | pin 5 `GPS_B` |
| Negro | GND | pin 7 GND |

Jumpers en modo **RS-485**: JP2 une `GPS_A` con `RS485_A` y JP3 une `GPS_B`
con `RS485_B` (para un GPS TTL serian `GPS_A`-`RxD` y `GPS_B`-`TxD`).
PA1 (DIR de U4) queda en 0 = recibiendo; solo sube al enviar un comando al
modulo con `gps_send_command()`.

### Que se decodifica

Con cualquier talker (`$GP`, `$GN`, `$BD`, `$GL`): RMC (hora, fecha, valido,
posicion, velocidad, rumbo), GGA (calidad del fix, satelites, HDOP, altitud),
GSA (sin fix / 2D / 3D) y VTG. Las sentencias con checksum malo se descartan.
Todo en enteros:

| Campo de `gps_data_t` | Unidad |
|---|---|
| `lat_e7`, `lon_e7` | grados x 1e7 (negativo = sur / oeste) |
| `alt_cm` | cm sobre el nivel del mar |
| `speed_mm_s` | mm/s |
| `course_cdeg` | centesimas de grado |
| `hdop_x100` | HDOP x 100 (0xFFFF = desconocido) |
| `fix_quality` / `fix_type` / `satellites` | GGA / GSA (1, 2 o 3 = 3D) / GGA |
| `hour` ... `year` | UTC |

API (`Core/Inc/gps.h`): `gps_init()`, `gps_poll()`, `gps_get_data(&g)` (true si
hay fix valido), `gps_link_ok()` (llegan bytes en los ultimos 2 s),
`gps_update_count()`, `gps_get_stats()` y `gps_send_command("PCAS02,200")`.
`gps_telemetry.c` le entrega estos datos al modulo CAN (`telemetry_gps_get()`).

### Ver el GPS por SWO

Cada segundo sale una linea, intercalada con las de la IMU:

```
GPS: FIX q1 3D sat 9 hdop 85 lat 4.8020567 lon -75.6927967 alt 145230 cm vel 132 mm/s rumbo 33562 cdeg 22:05:00 03/12/2026
GPS: sin fix q0 0D sat 0 hdop 9999 lat 0.0000000 lon 0.0000000 alt 0 cm ...
GPS: sin datos en USART2 (0 sentencias, 0 checksum malos)
```

- `sin datos en USART2`: no llega nada. Revisar alimentacion del GPS, los
  jumpers JP2/JP3 y si A/B estan invertidos (en RS-485 invertir verde/blanco).
- Muchos `checksum malos`: A/B invertidos, o baudrate equivocado (normal
  durante el primer segundo, mientras detecta 115200 o 9600).
- Por SWO al arrancar: `GPS: recibiendo a 115200 baudios` (ya configurado) o
  `GPS: configurando...` seguido de `GPS: configuracion OK`.
- `sin fix`: llegan datos pero aun no hay posicion (en exteriores tarda ~30 s
  en frio). La hora UTC suele aparecer antes que la posicion.

En Live Watch: `gps_nmea.data` y `gps_nmea.stats`.

### Comandos al modulo (opcional)

`gps_send_command()` agrega `$`, checksum y CRLF. Ejemplos del manual:
`PCAS02,200` (5 Hz), `PCAS04,7` (GPS+BDS+GLONASS). La autoconfiguracion ya
manda `PCAS03`, `PCAS01`, `PCAS02` y `PCAS00` (ver `gps.h`). En RS-485 el bus es half-duplex y el GPS transmite
cuando quiere, asi que un comando puede chocar con una sentencia: reenviarlo
si no surte efecto.

### Prueba del parser en el PC

```sh
cd firmware
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_gps_nmea.c Core/Src/gps_nmea.c -o test_gps && ./test_gps
```
## CAN

Cada muestra de la IMU (100 Hz) sale por CAN en dos tramas, mas una trama de
estado cada segundo y, cuando hay modulo GPS, cuatro tramas por cada fix.
Por defecto: **500 kbit/s**, IDs estandar desde **0x100**, little-endian.

| ID | Trama | Periodo |
|---|---|---|
| `0x100` | IMU_ACCEL: aceleracion X/Y/Z en mg | 10 ms |
| `0x101` | IMU_GYRO: giro X/Y/Z en 0.02 dps, temperatura | 10 ms |
| `0x102` | STATUS: estado IMU/GPS/CAN, tiempo encendido | 1 s |
| `0x110`-`0x113` | GPS: posicion, velocidad/altitud, fix, fecha/hora | cada fix |

El detalle de cada byte esta en [`docs/can_protocol.md`](docs/can_protocol.md) y
hay un DBC en [`docs/imugps2can.dbc`](docs/imugps2can.dbc) para abrirlo en SavvyCAN,
PCAN-View, BusMaster, etc.

- **Cambiar la velocidad:** `CAN_BITRATE` en `Core/Inc/can_bus.h`.
- **Cambiar los IDs:** `CAN_BASE_ID` en `Core/Inc/telemetry.h`.
- **Terminacion:** R9 (120 ohm) esta fija en la placa. El transceptor TJA1051T/3
  esta siempre activo (pin S a GND).
- **Probar:** conectar un adaptador USB-CAN a CAN_H/CAN_L en modo normal (no
  "listen only", tiene que hacer ACK) a 500 kbit/s. Deben aparecer 0x100 y 0x101
  a 100 Hz y 0x102 a 1 Hz.
- **SWO:** al arrancar sale una linea `CAN: 500000 bit/s, prescaler 4, 18 tq, muestreo 88 %`.
- **Live Watch:** `can_bus_stats` tiene las tramas enviadas (`tx_ok`), descartadas
  (`tx_dropped`, sube si nadie hace ACK) y los contadores de error del bxCAN.

## rusEFI e inclinacion

Detalle de las tramas en [`docs/can_protocol.md`](docs/can_protocol.md).

En rusEFI (TunerStudio):

- **IMU:** *CAN > Inertia Measurement Unit* = **MM5.10**. Quedan en el datalog
  `accelerationLat/Lon/Vert` y `gyroYaw` (gauges "Acceleration" y "Gyro").
  Van filtradas a 10 Hz para quitar vibracion (`MM510_LPF_ACC_HZ` /
  `MM510_LPF_GYRO_HZ` en `telemetry.h`; 0 = sin filtro). rusEFI recorta el yaw
  a +-32.7 grados/s (su canal es int16 x 0.001).
- **Velocidad GPS:** *Vehicle speed sensor > Enable CAN VSS* y tipo **BMW e46**.
  rusEFI la redondea a km/h enteros. Solo llega con fix del GPS.
- **Para que el modulo use la velocidad de rusEFI** (por ejemplo si tiene sensor
  de rueda): *CAN > Enable verbose CAN TX* con base 0x200 (por defecto). Si no
  llega, el modulo usa la del GPS.
- No activar las emulaciones de tablero Honda, Mazda ni VAG MQB (usan IDs que
  chocan).

**Inclinacion:** trama `0x103` (roll y pitch en 0.01 grados) para el dash. Se
calcula con giroscopio + acelerometro + velocidad. Montaje por defecto: placa
plana con la X del BMI088 hacia adelante; si va distinta cambiar
`IMU_MOUNT_X/Y/Z` en `Core/Inc/telemetry.h`. Prueba rapida: con la moto parada
y derecha debe dar ~0; apoyada en la pata lateral, unos -10 a -15 grados (a la
izquierda). Por SWO sale cada segundo una linea `INCL: roll ... pitch ...` con
la velocidad usada y su fuente.

**Calibrar el cero con el boton de reset (SW1):** con la moto derecha y quieta,
pulsar reset, esperar a que termine el barrido de LEDs (rojo, verde, azul,
amarillo) y pulsar reset otra vez enseguida (antes de 1.5 s). Azul y amarillo
alternan rapido: hay 2 s para soltar la placa y luego mide 1 s sin moverla.
Verde fijo 3 s = calibrado y guardado; rojo parpadeando 3 s = se movio o esta a
mas de 30 grados (repetir). SW2 (BOOT) no sirve: va al pin BOOT0, que el
firmware no puede leer. Al grabar con STM32CubeProgrammer no se dispara (usa
reset por software).

**Calibrar el cero por CAN:** con la moto derecha y quieta, mandar por CAN
la trama `0x10F` con `01 CA 1B` (desde SavvyCAN: *Send Frames*, o desde Lua de
rusEFI: `txCan(1, 0x10F, 0, {0x01, 0xCA, 0x1B})`). En ~1 s responde en `0x10E`
(byte 0 = 0 OK) y queda guardado en flash. `02 CA 1B` la borra. Hasta 30
grados. Detalle en `docs/can_protocol.md`.

**GPS a 10 Hz:** al arrancar el firmware configura el E108 a 115200 baudios,
10 Hz y solo GGA/GSA/RMC (si ya esta configurado, lo detecta y no hace nada).
Desactivar con `GPS_AUTOCONFIG 0` en `gps.h`.

Pruebas del calculo en el PC:

```sh
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_attitude.c Core/Src/attitude.c -lm -o test_att && ./test_att
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_lpf.c Core/Src/lpf.c -lm -o test_lpf && ./test_lpf
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc test/test_mount_cal.c Core/Src/mount_cal.c -lm -o test_cal && ./test_cal
```

## Compilar

Requisitos: `arm-none-eabi-gcc` (con newlib), CMake >= 3.22 y Ninja.

- Linux (Debian/Ubuntu): `sudo apt install gcc-arm-none-eabi libnewlib-arm-none-eabi cmake ninja-build`
- Windows / macOS: instalar la *Arm GNU Toolchain* de developer.arm.com, CMake y Ninja,
  o abrir la carpeta `firmware/` en VS Code con la extension *STM32Cube for VS Code*,
  que trae todo.

```sh
cd firmware
cmake --preset Debug        # o Release
cmake --build --preset Debug
```

Salida en `build/Debug/`: `imugps2can.elf`, `.hex` y `.bin`.

## Grabar

Con un ST-Link conectado a J2 (cable Tag-Connect TC2030):

- **STM32CubeProgrammer** (GUI o CLI):
  `STM32_Programmer_CLI -c port=SWD -w build/Debug/imugps2can.elf -v -rst`
- **OpenOCD**: `cmake --build --preset Debug --target flash`
  (equivale a `openocd -f interface/stlink.cfg -f target/stm32f3x.cfg -c "program build/Debug/imugps2can.elf verify reset exit"`)

Sin ST-Link tambien se puede usar el bootloader por USART: mantener BOOT (SW2),
pulsar NRST (SW1) y grabar el `.bin` con STM32CubeProgrammer por UART.
En el STM32F303K8 el bootloader escucha en USART1 (PA9/PA10) y USART2 (PA2/PA3).
PA9/PA10 son los LEDs verde y azul, asi que hay que usar USART2 a traves de los
pines del GPS (JP2/JP3 en modo TTL).

## VS Code

Abrir la carpeta `firmware/` (no la raiz del repo) en VS Code e instalar las
extensiones recomendadas (CMake Tools, C/C++, Cortex-Debug).

- **Compilar:** `Ctrl+Shift+B`.
- **Grabar:** `Terminal > Run Task...` y elegir *Grabar con ST-Link (STM32CubeProgrammer)*
  u *(OpenOCD)*. Compila antes de grabar.
- **Depurar:** `F5`, con *Depurar (ST-Link + OpenOCD)* o *Depurar (ST-Link GDB server de ST)*.
  La segunda usa el `ST-LINK_gdbserver` que traen STM32CubeIDE y STM32CubeCLT.

Las herramientas (`arm-none-eabi-gcc`, `cmake`, `ninja`, y `STM32_Programmer_CLI` u
`openocd`) tienen que estar en el PATH. La forma mas simple en Windows es instalar
**STM32CubeCLT** de ST, que trae el compilador, CMake, Ninja, el programador y el
GDB server.

## Estructura

```
firmware/
├── CMakeLists.txt, CMakePresets.json, cmake/   compilacion
├── STM32F303K8TX_FLASH.ld                      mapa de memoria
├── Core/Inc, Core/Src                          codigo de la aplicacion
├── Core/Startup                                startup de ST
└── Drivers/                                    HAL y CMSIS de ST (sin modificar)
```

Los drivers de ST vienen de `STMicroelectronics/stm32f3xx-hal-driver` (v1.5.9),
`STMicroelectronics/cmsis-device-f3` y `ARM-software/CMSIS_5`.
