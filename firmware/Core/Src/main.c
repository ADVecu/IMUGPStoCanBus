/**
 * @file    main.c
 * @brief   Firmware IMUGPStoCAN - paso 1: arranque del reloj y prueba de LEDs.
 *
 * Secuencia de prueba (se repite sin fin):
 *   1. Barrido: cada LED se enciende solo durante 500 ms, en orden
 *      ROJO (D4) -> VERDE (D5) -> AZUL (D6) -> AMARILLO (D7).
 *   2. Todos encendidos 1 s.
 *   3. Todos apagados 500 ms.
 *
 * Si un LED no enciende nunca, revisar su soldadura, su polaridad y su
 * resistencia en RN1. Si queda siempre encendido, revisar cortos a GND en
 * el catodo.
 */
#include "main.h"
#include "board.h"
#include "led.h"

#define STEP_MS     500U
#define ALL_ON_MS   1000U

static void SystemClock_Config(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    led_init();

    for (;;) {
        for (int i = 0; i < LED_COUNT; i++) {
            led_all(false);
            led_set((led_t)i, true);
            HAL_Delay(STEP_MS);
        }

        led_all(true);
        HAL_Delay(ALL_ON_MS);

        led_all(false);
        HAL_Delay(STEP_MS);
    }
}

/**
 * HSE 8 MHz -> PLL x9 -> SYSCLK 72 MHz.
 * AHB 72 MHz, APB1 36 MHz (maximo, y lo que usa bxCAN), APB2 72 MHz.
 * Si el cristal no arranca, cae a HSI (8 MHz / 2 x 16 = 64 MHz) para que la
 * prueba de LEDs siga funcionando (los tiempos quedan casi iguales porque
 * HAL recalcula el SysTick con la frecuencia real).
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;

    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        /* El cristal Y1 no arranco: usar HSI para que la prueba siga. */
        osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        osc.HSEState       = RCC_HSE_OFF;
        osc.HSIState       = RCC_HSI_ON;
        osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        osc.PLL.PLLSource  = RCC_PLLSOURCE_HSI;
        osc.PLL.PLLMUL     = RCC_PLL_MUL16;
        if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
            Error_Handler();
        }
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * Error fatal: los 4 LEDs parpadean juntos rapido (100 ms).
 * Usa un retardo por bucle porque el SysTick puede no estar bien configurado.
 */
void Error_Handler(void)
{
    __disable_irq();
    led_init();
    for (;;) {
        led_all(true);
        for (volatile uint32_t i = 0; i < 200000U; i++) { }
        led_all(false);
        for (volatile uint32_t i = 0; i < 200000U; i++) { }
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
    Error_Handler();
}
#endif
