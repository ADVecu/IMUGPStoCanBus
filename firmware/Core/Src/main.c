/**
 * @file    main.c
 * @brief   Firmware IMUGPStoCAN - paso 4: IMU BMI088 y GPS enviados por CAN.
 *
 * El GPS (Ebyte E108-GN03G-485) se recibe por DMA sin bloquear (gps.c) y se
 * imprime una linea por SWO cada segundo. Ver README.
 *
 * Al arrancar hace un barrido corto de los 4 LEDs (prueba de LEDs) y luego
 * inicializa el BMI088. Lee acelerometro y giroscopio a 100 Hz y manda una
 * linea de texto por SWO cada 100 ms. Los datos tambien quedan en la variable
 * global `imu` para verlos con Live Watch en el depurador.
 *
 * Cada muestra de la IMU sale por CAN (500 kbit/s por defecto), junto con una
 * trama de estado cada 1 s y las del GPS si hay modulo GPS. Formato en
 * docs/can_protocol.md.
 *
 * LEDs:
 *   - VERDE parpadea (1 Hz)      -> IMU OK, leyendo.
 *   - AZUL encendido             -> placa inclinada mas de ~30 grados
 *                                   (|ax| o |ay| > 0.5 g). Sirve para ver sin
 *                                   depurador que los datos son reales.
 *   - AMARILLO encendido         -> girando a mas de 30 dps en algun eje.
 *   - ROJO fijo                  -> el acelerometro no responde (ID != 0x1E).
 *   - ROJO + AMARILLO fijos      -> el giroscopio no responde (ID != 0x0F).
 *   - ROJO parpadea rapido       -> respondio el ID pero fallo la
 *                                   configuracion, o hay errores de SPI.
 * Si la IMU falla, se reintenta cada 1 s.
 */
#include "main.h"
#include "board.h"
#include "bmi088.h"
#include "gps.h"
#include "led.h"
#include "swo.h"
#include "telemetry.h"

#include <stdlib.h>

#define SAMPLE_MS       10U     /* 100 Hz, igual que el ODR configurado */
#define PRINT_MS        100U
#define GPS_PRINT_MS    1000U
#define TEMP_MS         1000U
#define RETRY_MS        1000U

#define TILT_MG         500     /* ~30 grados */
#define ROTATION_CDPS   3000    /* 30 dps */

/* Visible en el depurador (Live Watch / Watch). */
volatile bmi088_data_t imu;
volatile bmi088_status_t imu_status;
volatile uint8_t imu_acc_id;
volatile uint8_t imu_gyr_id;
volatile uint32_t imu_samples;
volatile uint32_t imu_spi_errors;

/*
 * Calibracion con el boton de reset (SW1): dos pulsaciones seguidas (la segunda
 * menos de DOUBLE_RESET_MS despues de que termina el barrido de LEDs) piden la
 * calibracion de montaje. SW2 (BOOT) no se puede leer: va al pin BOOT0, que no
 * es un GPIO. Esta variable sobrevive al reset por NRST (seccion .noinit).
 */
#define DOUBLE_RESET_MAGIC  0xCA1B0D0EU
#define DOUBLE_RESET_MS     1500U
#define CAL_DELAY_MS        2000U   /* para soltar la placa / la moto */
static uint32_t double_reset_flag __attribute__((section(".noinit")));
static uint32_t boot_ms;

static void SystemClock_Config(void);
static void led_sweep(void);
static void imu_run(void);
static void show_error(bmi088_status_t st);
static void gps_print(void);
static void wait_ms(uint32_t ms);

static const char *status_str(bmi088_status_t st)
{
    switch (st) {
    case BMI088_OK:             return "OK";
    case BMI088_ERR_SPI:        return "error SPI";
    case BMI088_ERR_ACC_ID:     return "acelerometro no responde";
    case BMI088_ERR_GYR_ID:     return "giroscopio no responde";
    case BMI088_ERR_ACC_CONFIG: return "acelerometro no acepta la configuracion";
    case BMI088_ERR_GYR_CONFIG: return "giroscopio no acepta la configuracion";
    }
    return "?";
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* Solo cuenta un reset por el pin NRST (boton), no encendido, ni reset por
     * software (el que hace STM32CubeProgrammer al grabar), ni watchdog. */
    uint32_t csr = RCC->CSR;
    bool pin_reset = (csr & RCC_CSR_PINRSTF) != 0U &&
                     (csr & (RCC_CSR_PORRSTF | RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF |
                             RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF)) == 0U;
    RCC->CSR |= RCC_CSR_RMVF;
    bool calibrate_request = pin_reset && double_reset_flag == DOUBLE_RESET_MAGIC;
    double_reset_flag = 0;

    led_init();
    led_sweep();
    gps_init();

    /* Ventana para la segunda pulsacion (despues del barrido de LEDs). */
    if (!calibrate_request) {
        double_reset_flag = DOUBLE_RESET_MAGIC;
    }
    boot_ms = HAL_GetTick();

    swo_printf("\r\nIMUGPStoCAN - prueba BMI088, SYSCLK %lu Hz\r\n",
               (unsigned long)SystemCoreClock);
    telemetry_init();
    if (calibrate_request) {
        swo_puts("Doble reset: calibracion de montaje en 2 s, no mover\r\n");
        telemetry_start_calibration(CAL_DELAY_MS);
    }

    for (;;) {
        uint8_t acc_id, gyr_id;
        bmi088_status_t st = bmi088_init();
        imu_status = st;

        bmi088_read_ids(&acc_id, &gyr_id);
        imu_acc_id = acc_id;
        imu_gyr_id = gyr_id;
        swo_printf("BMI088: ID acel 0x%02X (esperado 0x%02X), ID giro 0x%02X (esperado 0x%02X): %s\r\n",
                   acc_id, BMI088_ACC_CHIP_ID, gyr_id, BMI088_GYR_CHIP_ID, status_str(st));

        if (st == BMI088_OK) {
            imu_run();      /* solo vuelve si hay demasiados errores de SPI */
        } else {
            show_error(st);
        }
    }
}

/** Barrido corto de los LEDs al arrancar (confirma que el firmware corre). */
static void led_sweep(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        led_all(false);
        led_set((led_t)i, true);
        HAL_Delay(150);
    }
    led_all(false);
}

/** Como HAL_Delay, pero sigue enviando el estado y el GPS por CAN. */
static void wait_ms(uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < ms) {
        if (double_reset_flag != 0U && HAL_GetTick() - boot_ms >= DOUBLE_RESET_MS) {
            double_reset_flag = 0;
        }
        gps_poll();
        telemetry_poll(imu_status);
    }
}

/** Muestra el error en los LEDs durante RETRY_MS. */
static void show_error(bmi088_status_t st)
{
    led_all(false);
    switch (st) {
    case BMI088_ERR_ACC_ID:
        led_set(LED_RED, true);
        wait_ms(RETRY_MS);
        break;
    case BMI088_ERR_GYR_ID:
        led_set(LED_RED, true);
        led_set(LED_YELLOW, true);
        wait_ms(RETRY_MS);
        break;
    default:
        for (uint32_t t = 0; t < RETRY_MS; t += 100U) {
            led_toggle(LED_RED);
            wait_ms(100);
        }
        break;
    }
    led_all(false);
}

static void imu_run(void)
{
    bmi088_data_t d = {0};
    uint32_t next_sample = HAL_GetTick();
    uint32_t last_print = next_sample;
    uint32_t last_temp = next_sample - TEMP_MS;
    uint32_t last_blink = next_sample;
    uint32_t consecutive_errors = 0;
    uint32_t last_gps_print = next_sample;

    swo_puts("ax_mg ay_mg az_mg  gx_cdps gy_cdps gz_cdps  temp_dC\r\n");

    for (;;) {
        uint32_t now = HAL_GetTick();
        if (double_reset_flag != 0U && now - boot_ms >= DOUBLE_RESET_MS) {
            double_reset_flag = 0;  /* se acabo la ventana de la 2da pulsacion */
        }
        gps_poll();
        if (now - last_gps_print >= GPS_PRINT_MS) {
            last_gps_print = now;
            gps_print();
        }
        telemetry_poll(imu_status);
        if ((int32_t)(now - next_sample) < 0) {
            continue;
        }
        next_sample += SAMPLE_MS;
        if ((int32_t)(now - next_sample) > 0) {
            next_sample = now + SAMPLE_MS;   /* nos atrasamos: no acumular */
        }

        bool read_temp = (now - last_temp) >= TEMP_MS;
        if (read_temp) {
            last_temp = now;
        }

        if (bmi088_read(&d, read_temp) != BMI088_OK) {
            imu_spi_errors++;
            if (++consecutive_errors >= 10U) {
                imu_status = BMI088_ERR_SPI;
                swo_puts("BMI088: demasiados errores de SPI, reiniciando\r\n");
                show_error(BMI088_ERR_SPI);
                return;
            }
            continue;
        }
        consecutive_errors = 0;
        imu_samples++;
        imu = d;
        telemetry_send_imu(&d, BMI088_OK);

        bool tilted = abs((int)d.acc_mg[0]) > TILT_MG || abs((int)d.acc_mg[1]) > TILT_MG;
        bool rotating = false;
        for (int i = 0; i < 3; i++) {
            if (abs((int)d.gyr_cdps[i]) > ROTATION_CDPS) {
                rotating = true;
            }
        }
        switch (telemetry_cal_led(now)) {
        case CAL_LED_RUNNING:   /* azul y amarillo alternando rapido */
            led_set(LED_RED, false);
            led_set(LED_GREEN, false);
            led_set(LED_BLUE, (now / 100U) % 2U == 0U);
            led_set(LED_YELLOW, (now / 100U) % 2U != 0U);
            break;
        case CAL_LED_OK:        /* verde fijo 3 s */
            led_set(LED_RED, false);
            led_set(LED_GREEN, true);
            led_set(LED_BLUE, false);
            led_set(LED_YELLOW, false);
            break;
        case CAL_LED_FAIL:      /* rojo parpadeando rapido 3 s */
            led_set(LED_RED, (now / 100U) % 2U == 0U);
            led_set(LED_GREEN, false);
            led_set(LED_BLUE, false);
            led_set(LED_YELLOW, false);
            break;
        default:
            led_set(LED_RED, false);
            led_set(LED_BLUE, tilted);
            led_set(LED_YELLOW, rotating);
            if (now - last_blink >= 500U) {
                last_blink = now;
                led_toggle(LED_GREEN);
            }
            break;
        }

        if (now - last_print >= PRINT_MS) {
            last_print = now;
            swo_printf("%6ld %6ld %6ld  %7ld %7ld %7ld  %4ld\r\n",
                       (long)d.acc_mg[0], (long)d.acc_mg[1], (long)d.acc_mg[2],
                       (long)d.gyr_cdps[0], (long)d.gyr_cdps[1], (long)d.gyr_cdps[2],
                       (long)d.temp_dc);
        }
    }
}

/** Una linea por SWO con el estado del GPS (enteros: newlib-nano sin float). */
static void gps_print(void)
{
    gps_data_t g;
    bool fix = gps_get_data(&g);
    const gps_nmea_stats_t *st = gps_get_stats();

    static const char *const src_name[] = { "ninguna", "rusEFI", "GPS" };
    int32_t r = (int32_t)(telemetry_attitude.roll_deg * 10.0f);
    int32_t p = (int32_t)(telemetry_attitude.pitch_deg * 10.0f);
    unsigned src = (unsigned)telemetry_attitude.speed_src;
    swo_printf("INCL: roll %s%ld.%ld pitch %s%ld.%ld grados, vel %lu km/h (%s), GPS %lu baud\r\n",
               r < 0 ? "-" : "", (long)(labs(r) / 10), (long)(labs(r) % 10),
               p < 0 ? "-" : "", (long)(labs(p) / 10), (long)(labs(p) % 10),
               (unsigned long)telemetry_attitude.speed_kmh,
               src < 3U ? src_name[src] : "?", (unsigned long)gps_baud());

    if (!gps_link_ok()) {
        swo_printf("GPS: sin datos en USART2 (%lu sentencias, %lu checksum malos)\r\n",
                   (unsigned long)st->sentences, (unsigned long)st->checksum_errors);
        return;
    }
    uint32_t alat = (uint32_t)(g.lat_e7 < 0 ? -g.lat_e7 : g.lat_e7);
    uint32_t alon = (uint32_t)(g.lon_e7 < 0 ? -g.lon_e7 : g.lon_e7);
    swo_printf("GPS: %s q%u %uD sat %u hdop %u lat %s%lu.%07lu lon %s%lu.%07lu "
               "alt %ld cm vel %lu mm/s rumbo %u cdeg %02u:%02u:%02u %02u/%02u/%04u\r\n",
               fix ? "FIX" : "sin fix", g.fix_quality, g.fix_type, g.satellites,
               g.hdop_x100,
               g.lat_e7 < 0 ? "-" : "", (unsigned long)(alat / 10000000U),
               (unsigned long)(alat % 10000000U),
               g.lon_e7 < 0 ? "-" : "", (unsigned long)(alon / 10000000U),
               (unsigned long)(alon % 10000000U),
               (long)g.alt_cm, (unsigned long)g.speed_mm_s, g.course_cdeg,
               g.hour, g.minute, g.second, g.day, g.month, g.year);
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
