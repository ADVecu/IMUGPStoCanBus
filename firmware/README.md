# Firmware IMUGPStoCAN

Firmware para el modulo que lee la IMU de la placa (BMI088) y un GPS por serie,
y envia los datos por CAN.

**Estado actual:** paso 1, arranque del reloj y prueba de LEDs.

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

## Prueba de LEDs

Al encender, se repite esta secuencia:

1. Cada LED se enciende solo durante 500 ms: rojo, verde, azul, amarillo.
2. Los cuatro encendidos 1 s.
3. Todos apagados 500 ms.

D3 debe estar encendido siempre que haya 12 V.
Si los cuatro parpadean juntos muy rapido, el firmware cayo en `Error_Handler`.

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
