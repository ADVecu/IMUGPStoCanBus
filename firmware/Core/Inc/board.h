/**
 * @file    board.h
 * @brief   Mapa de pines de la placa IMUGPStoCAN (MCU U2 = STM32F303K8T6, LQFP32).
 *
 * Extraido del proyecto KiCad (IMUGPStoCAN.kicad_sch / .kicad_pcb).
 * Si cambia el esquematico, actualizar este archivo.
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f3xx_hal.h"

/* -------------------------------------------------------------------------
 * Reloj: cristal Y1 = 8 MHz en PF0/PF1 (HSE). SYSCLK = 72 MHz por PLL x9.
 * ------------------------------------------------------------------------- */
#define BOARD_HSE_HZ            8000000U

/* -------------------------------------------------------------------------
 * LEDs de usuario.
 * Anodo -> RN1 (470 ohm) -> +3.3V, catodo -> pin del MCU.
 * => ACTIVOS EN BAJO: escribir 0 enciende el LED, 1 lo apaga.
 *
 * D3 (azul, 0402) es el LED de alimentacion en 12V_PROT, no lo controla el MCU.
 * ------------------------------------------------------------------------- */
#define LED1_PORT               GPIOA   /* D4 ROJO     - pin 18 */
#define LED1_PIN                GPIO_PIN_8
#define LED2_PORT               GPIOA   /* D5 VERDE    - pin 19 */
#define LED2_PIN                GPIO_PIN_9
#define LED3_PORT               GPIOA   /* D6 AZUL     - pin 20 */
#define LED3_PIN                GPIO_PIN_10
#define LED4_PORT               GPIOB   /* D7 AMARILLO - pin 27 */
#define LED4_PIN                GPIO_PIN_4

#define LED_ON_LEVEL            GPIO_PIN_RESET
#define LED_OFF_LEVEL           GPIO_PIN_SET

/* -------------------------------------------------------------------------
 * IMU U6 = Bosch BMI088 en SPI1 (PS = GND -> modo SPI).
 * SDO1 (acel) y SDO2 (giro) estan unidos -> un solo MISO.
 * ------------------------------------------------------------------------- */
#define IMU_SPI                 SPI1
#define IMU_SCK_PORT            GPIOA   /* PA5 - SPI1_SCK  (AF5) */
#define IMU_SCK_PIN             GPIO_PIN_5
#define IMU_MISO_PORT           GPIOA   /* PA6 - SPI1_MISO (AF5), SDO1/SDO2 */
#define IMU_MISO_PIN            GPIO_PIN_6
#define IMU_MOSI_PORT           GPIOA   /* PA7 - SPI1_MOSI (AF5), SDI */
#define IMU_MOSI_PIN            GPIO_PIN_7
#define IMU_CS_ACC_PORT         GPIOA   /* PA4 - CSB1 (acelerometro), pull-up R6 */
#define IMU_CS_ACC_PIN          GPIO_PIN_4
#define IMU_CS_GYR_PORT         GPIOB   /* PB0 - CSB2 (giroscopio), pull-up R7 */
#define IMU_CS_GYR_PIN          GPIO_PIN_0
#define IMU_INT_ACC_PORT        GPIOB   /* PB1 - INT1 (acelerometro) */
#define IMU_INT_ACC_PIN         GPIO_PIN_1
#define IMU_INT_GYR_PORT        GPIOA   /* PA0 - INT3 (giroscopio) */
#define IMU_INT_GYR_PIN         GPIO_PIN_0
/* INT2 e INT4 del BMI088 no estan conectados al MCU. */

/* -------------------------------------------------------------------------
 * GPS en USART2. Seleccion con jumpers JP2/JP3:
 *   - TTL directo: GPS_A <-> RxD, GPS_B <-> TxD
 *   - RS-485 por U4 (SN65HVD1781): DIR controla DE/~RE (R5 pull-down => recibe)
 * ------------------------------------------------------------------------- */
#define GPS_UART                USART2
#define GPS_TX_PORT             GPIOA   /* PA2 - USART2_TX (AF7) */
#define GPS_TX_PIN              GPIO_PIN_2
#define GPS_RX_PORT             GPIOA   /* PA3 - USART2_RX (AF7), pull-up R4 */
#define GPS_RX_PIN              GPIO_PIN_3
#define RS485_DIR_PORT          GPIOA   /* PA1 - DE/~RE de U4, 1 = transmitir */
#define RS485_DIR_PIN           GPIO_PIN_1

/* -------------------------------------------------------------------------
 * CAN: transceptor U5 = TJA1051T/3 (pin S a GND -> siempre modo normal).
 * Terminacion R9 = 120 ohm en la placa.
 * ------------------------------------------------------------------------- */
#define CAN_RX_PORT             GPIOA   /* PA11 - CAN_RX (AF9) */
#define CAN_RX_PIN              GPIO_PIN_11
#define CAN_TX_PORT             GPIOA   /* PA12 - CAN_TX (AF9) */
#define CAN_TX_PIN              GPIO_PIN_12

/* -------------------------------------------------------------------------
 * Depuracion: conector J2 (Tag-Connect TC2030-NL): SWDIO PA13, SWCLK PA14,
 * SWO PB3, NRST. PA15, PB5, PB6, PB7 libres (sin conexion).
 * ------------------------------------------------------------------------- */

#endif /* BOARD_H */
