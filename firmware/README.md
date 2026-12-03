# Firmware IMUGPStoCAN

Firmware para el modulo que lee la IMU de la placa (BMI088) y un GPS por serie,
y envia los datos por CAN.

**Estado actual:** paso 3, los datos de la IMU BMI088 salen por CAN a 500 kbit/s
(con salida por SWO). Las tramas de GPS ya estan definidas y salen cuando se
agrega el modulo GPS.

## Hardware (segun el proyecto KiCad)

| Bloque | Componente | Interfaz en el MCU |
|---|---|---|
| MCU | U2 STM32F303K8T6 (Cortex-M4F, 64 KB flash, 12 KB RAM, LQFP32) | |
| Reloj | Y1 cristal 8 MHz | PF0 / PF1 (HSE), SYSCLK 72 MHz |
| IMU | U6 Bosch BMI088 | SPI1: SCK PA5, MISO PA6, MOSI PA7, CS acel PA4, CS giro PB0, INT acel PB1, INT giro PA0 |
| GPS | por J1 (TTL directo o RS-485 con U4 SN65HVD1781, segun JP2/JP3) | USART2: TX PA2, RX PA3, DIR RS-485 PA1 |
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
